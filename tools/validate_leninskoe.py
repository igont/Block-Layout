"""Проверить полные снимки Ленинского через fb-layout и сравнить повторные прогоны."""

from __future__ import annotations

import argparse
from contextlib import nullcontext
from statistics import median
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

if __package__:
    from .adapt_layout_fixture import adapt, read_json
else:
    from adapt_layout_fixture import adapt, read_json


ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "tests" / "fixtures" / "leninskoe"
PROJECTS = ("dom", "banya", "garazh")
IDENTITY = ("request_id", "snapshot_hash", "coordinate_system", "profile", "catalog", "scope")


def check_snapshot(source: dict, observed: dict) -> list[str]:
    problems = []
    for key in ("schema_version", "project_name", "project_id", "snapshot_hash", "z0_mm", "metadata"):
        if key not in source or source[key] != observed.get(key):
            problems.append(f"Снимок и наблюдение расходятся по полю {key}")
    seen = set()
    sections = source["metadata"]["sections"]
    for section, key in (("wallVolumes", "wall_volumes"), ("openingVolumes", "opening_volumes"),
                         ("beams", "beams")):
        rows = source[key]
        if not isinstance(rows, list) or len(rows) != sections[section]["selected_count"]:
            problems.append(f"Число записей {key} расходится с selected_count")
            if not isinstance(rows, list):
                continue
        for row in rows:
            guid = row.get("guid")
            if not isinstance(guid, str) or not guid.strip() or guid in seen:
                problems.append(f"Пустой или повторный GUID в {key}: {guid!r}")
            else:
                seen.add(guid)
    return problems


def id_set(blocks: object, label: str, problems: list[str]) -> set[str]:
    if not isinstance(blocks, list):
        problems.append(f"{label} не содержит массива blocks")
        return set()
    ids = set()
    for block in blocks:
        block_id = block.get("id") if isinstance(block, dict) else None
        if not isinstance(block_id, str) or not block_id or block_id in ids:
            problems.append(f"Пустой или повторный id блока в {label}: {block_id!r}")
        else:
            ids.add(block_id)
    return ids


def check_result(result: dict, candidate_ids: set[str] | None, request: dict, course_centimm: int) -> list[str]:
    problems = [f"Идентификатор результата расходится с запросом по полю {key}"
                for key in IDENTITY if result.get(key) != request[key]]
    if result.get("kind") != "layout_result":
        problems.append("Результат должен иметь kind=layout_result")
    if result.get("status") != "success":
        problems.append(f"Расчёт не завершился успехом: status={result.get('status')!r}")
        if (result.get("status") != "failure" or result.get("format") != "fb-layout/1"
                or not isinstance(result.get("diagnostics"), list) or not result["diagnostics"]
                or any(key in result for key in ("blocks", "warnings", "beam_adjustments", "lamellas"))):
            problems.append("Ответ об отказе должен содержать диагностику без результатов раскладки")
        return problems

    if result.get("format") != "fb-layout-codes/1":
        problems.append("Кодовый результат должен иметь format=fb-layout-codes/1")
    if result.get("lamellas") != []:
        problems.append("Ответ на blocks_layout_request должен содержать пустой массив lamellas")
    if "diagnostics" in result or not isinstance(result.get("warnings", []), list):
        problems.append("Успешный ответ передаёт замечания в массиве warnings")

    blocks = result.get("blocks")
    ids = id_set(blocks, "результате", problems)
    if candidate_ids is not None:
        missing, added = candidate_ids - ids, ids - candidate_ids
        if missing or added:
            problems.append(f"Кодовый результат изменил набор блоков: пропущено {len(missing)}, добавлено {len(added)}")

    walls = {wall["id"] for wall in request["model"]["wall_volumes"]}
    z0_centimm = round(request["coordinate_system"]["z0_mm"] * 100)
    for block in blocks if isinstance(blocks, list) else []:
        if not isinstance(block, dict):
            continue
        block_id = block.get("id")
        wall_ids = block.get("wall_ids")
        sources = block.get("source_ids")
        if (not isinstance(wall_ids, list) or not wall_ids or not isinstance(sources, list)
                or any(not isinstance(wall_id, str) or wall_id not in walls or wall_id not in sources
                       for wall_id in wall_ids)):
            problems.append(f"Блок {block_id!r} потерял связь с исходными стенами")
        course = block.get("course_index")
        placement = block.get("placement")
        origin = placement.get("origin_mm") if isinstance(placement, dict) else None
        if (type(course) is not int or not isinstance(origin, list) or len(origin) != 3
                or type(origin[2]) not in (int, float)
                or origin[2] != (z0_centimm + course * course_centimm) / 100):
            problems.append(f"Высота блока {block_id!r} расходится с его венцом")
        if any(type(block.get(key)) not in (int, float) or not block[key] > 0
               for key in ("length_mm", "nominal_length_mm", "width_mm", "height_mm")):
            problems.append(f"Блок {block_id!r} имеет некорректные размеры")
    return problems


def candidate_digest(candidate: dict) -> str:
    stable = {key: value for key, value in candidate.items() if key != "elapsed_ms"}
    payload = json.dumps(stable, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def peak_working_set_bytes(process: subprocess.Popen) -> int | None:
    if os.name != "nt":
        return None
    import ctypes
    from ctypes import wintypes

    class ProcessMemoryCounters(ctypes.Structure):
        _fields_ = [("cb", wintypes.DWORD), ("page_fault_count", wintypes.DWORD)] + [
            (field, ctypes.c_size_t) for field in (
                "peak_working_set", "working_set", "peak_paged_pool", "paged_pool",
                "peak_nonpaged_pool", "nonpaged_pool", "pagefile_usage", "peak_pagefile_usage",
            )
        ]

    try:
        query = ctypes.WinDLL("psapi").GetProcessMemoryInfo
        query.argtypes = (wintypes.HANDLE, ctypes.POINTER(ProcessMemoryCounters), wintypes.DWORD)
        query.restype = wintypes.BOOL
        counters = ProcessMemoryCounters()
        counters.cb = ctypes.sizeof(counters)
        # Popen сохраняет дескриптор Windows и после завершения дочернего процесса.
        if query(int(process._handle), ctypes.byref(counters), counters.cb):
            return counters.peak_working_set
    except (AttributeError, OSError):
        pass
    return None


def read_output(path: Path, problems: list[str], *, ignore_elapsed: bool = False) -> tuple[dict | None, str | None]:
    try:
        raw = path.read_bytes()
        value = json.loads(raw)
        if not isinstance(value, dict):
            raise ValueError("ожидался объект JSON")
        digest = candidate_digest(value) if ignore_elapsed else hashlib.sha256(raw).hexdigest()
        return value, digest
    except (OSError, ValueError) as error:
        problems.append(f"Не удалось прочитать {path.name}: {error}")
        return None, None


def run_once(binary: Path, profile: Path, directory: Path, request: dict, course_centimm: int) -> dict:
    result_path = directory / "result.json"
    candidate_path = directory / "candidate.json"
    args = [str(binary), "--request", str(directory.parent / "request.json"), "--profile", str(profile),
            "--result", str(result_path), "--candidate", str(candidate_path)]
    started = time.perf_counter()
    with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as process:
        stdout, stderr = process.communicate()
        wall_ms = round((time.perf_counter() - started) * 1000, 2)
        peak = peak_working_set_bytes(process)
    problems = []
    result, result_sha256 = read_output(result_path, problems)
    candidate, candidate_sha256 = read_output(candidate_path, problems, ignore_elapsed=True)
    layout_ms = candidate.get("elapsed_ms") if candidate is not None else None
    candidate_ids = None
    if candidate is not None:
        candidate_ids = id_set(candidate.get("blocks"), "кандидате", problems)
        if not isinstance(candidate.get("diagnostics"), list) or type(layout_ms) is not int or layout_ms < 0:
            problems.append("Кандидат должен содержать массив diagnostics и неотрицательное elapsed_ms")
    if result is not None:
        problems.extend(check_result(result, candidate_ids, request, course_centimm))
    if process.returncode:
        detail = stderr.decode("utf-8", errors="replace").strip()
        problems.append(f"fb-layout завершился с кодом {process.returncode}" + (f": {detail}" if detail else ""))
    result = result or {}
    stages = {}
    for token in stdout.decode("utf-8", errors="replace").split():
        key, _, value = token.partition("=")
        if key in ("candidate_ms", "export_ms", "publish_ms") and value.isdecimal():
            stages[key] = int(value)
    return {
        **stages,
        "exit_code": process.returncode, "status": result.get("status"),
        "wall_ms": wall_ms, "layout_ms": layout_ms, "peak_working_set_bytes": peak,
        "result_sha256": result_sha256,
        "candidate_sha256": candidate_sha256,
        "computed_blocks": len(result["blocks"]) if isinstance(result.get("blocks"), list) else None,
        "warnings": result.get("warnings", []), "diagnostics": result.get("diagnostics", []),
        "candidate_diagnostics": candidate.get("diagnostics", []) if candidate is not None else [],
        "problems": problems,
    }


def run_project(name: str, binary: Path, profile_path: Path, profile: dict, repeats: int) -> dict:
    report = {"project": name, "runs": [], "problems": []}
    problems = report["problems"]
    try:
        source = read_json(FIXTURES / name / "input.json.gz")
        observed = read_json(FIXTURES / name / "observed.json.gz")
        problems.extend(check_snapshot(source, observed))
        observed_blocks = observed.get("observed_blocks")
        if isinstance(observed_blocks, list):
            report["observed_blocks_characterization"] = len(observed_blocks)
        else:
            problems.append("Снимок наблюдений не содержит массива observed_blocks")
        request = adapt(source, profile)
        request["kind"] = "blocks_layout_request"
        report["snapshot_hash"] = request["snapshot_hash"]
        report["input_counts"] = {key: len(rows) for key, rows in request["model"].items()}
        with tempfile.TemporaryDirectory(prefix=f"fb-layout-{name}-") as temporary:
            directory = Path(temporary)
            (directory / "request.json").write_text(json.dumps(request, ensure_ascii=False, allow_nan=False),
                                                     encoding="utf-8")
            reference_hashes = {}
            for index in range(1, repeats + 1):
                print(f"{name}: прогон {index}/{repeats}", file=sys.stderr, flush=True)
                run_directory = directory / str(index)
                run_directory.mkdir()
                run = run_once(binary, profile_path, run_directory, request, profile["index_centimm"])
                for key, label in (("result_sha256", "результат"), ("candidate_sha256", "кандидат")):
                    digest = run[key]
                    if digest is not None:
                        baseline, baseline_index = reference_hashes.setdefault(key, (digest, index))
                        if digest != baseline:
                            run["problems"].append(f"Между прогонами {baseline_index} и {index} изменился {label}")
                report["runs"].append(run)
                problems.extend(f"Прогон {index}: {problem}" for problem in run["problems"])
    except (OSError, ValueError, KeyError, TypeError) as error:
        problems.append(f"Проверку снимка не удалось завершить: {error}")
    return report


def print_summary(report: dict) -> None:
    name = {"dom": "Дом", "banya": "Баня", "garazh": "Гараж"}[report["project"]]
    if report["problems"]:
        print(f"{name} — проверка не пройдена. {report['problems'][0]}")
        return
    runs = report["runs"][1:] or report["runs"]
    wall = median(row["wall_ms"] for row in runs)
    layout = median(row["layout_ms"] for row in runs)
    peaks = [row["peak_working_set_bytes"] for row in runs if row["peak_working_set_bytes"] is not None]
    memory = f"{median(peaks) / 2**20:.1f} МиБ" if peaks else "нет замера"
    print(f"{name} — {runs[0]['computed_blocks']} блоков, предупреждений {len(runs[0]['warnings'])}. "
          f"Весь запуск {wall:.0f} мс, расчёт {layout:.0f} мс, пик ОЗУ {memory}.", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path,
                        default=ROOT / "target" / "release" / ("fb-layout.exe" if os.name == "nt" else "fb-layout"))
    parser.add_argument("--profile", type=Path, default=ROOT / "profiles" / "banya-prototype.json")
    parser.add_argument("--project", choices=PROJECTS, action="append",
                        help="Снимок для проверки. Можно указать несколько раз. По умолчанию проверяются все.")
    parser.add_argument("--repeat", type=int, default=2, help="Число прогонов каждого снимка. По умолчанию 2.")
    parser.add_argument("--save", action="store_true",
                        help="Сохранить полный журнал в target/measurements, вывести краткие итоги.")
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat должен быть положительным целым числом")
    binary = args.binary.resolve()
    if not binary.is_file():
        parser.error(f"Не найден исполняемый файл {binary}; соберите cargo build --release --locked или укажите --binary")
    profile_path = args.profile.resolve()
    try:
        profile = read_json(profile_path)
    except (OSError, ValueError) as error:
        parser.error(f"Не удалось прочитать профиль {profile_path}: {error}")
    build = {"binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
             "profile_sha256": hashlib.sha256(profile_path.read_bytes()).hexdigest()}
    destination = nullcontext(sys.stdout)
    if args.save:
        directory = ROOT / "target" / "measurements"
        directory.mkdir(parents=True, exist_ok=True)
        destination = tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=directory,
                                                  prefix="leninskoe-", suffix=".jsonl", delete=False)
        if args.repeat > 1:
            print("В сводке показаны медианы после первого запуска.")
        print(f"Подробный журнал записывается в {destination.name}", flush=True)
    failed = False
    with destination as stream:
        for name in dict.fromkeys(args.project or PROJECTS):
            report = run_project(name, binary, profile_path, profile, args.repeat)
            report.update(build)
            print(json.dumps(report, ensure_ascii=False), file=stream, flush=True)
            if args.save:
                print_summary(report)
            failed |= bool(report["problems"])
    return int(failed)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
    raise SystemExit(main())
