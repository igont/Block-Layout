"""Проверки границы между проверкой снимков и CLI fb-layout."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from tools import validate_leninskoe as validator


def snapshot():
    volume = {"startXmm": 0, "startYmm": 0, "endXmm": 1000, "endYmm": 0,
              "startBottomZmm": -63, "endBottomZmm": -63, "startTopZmm": 126, "endTopZmm": 126,
              "thicknessMm": 193}
    return {
        "schema_version": 1, "project_name": "Снимок", "project_id": "demo",
        "snapshot_hash": "a" * 64, "z0_mm": -63,
        "metadata": {"sections": {key: {"selected_count": 1} for key in ("wallVolumes", "openingVolumes", "beams")}},
        "wall_volumes": [dict(volume, guid="wall", purposeType=1)],
        "opening_volumes": [dict(volume, guid="opening", openingType="DOOR")],
        "beams": [{"guid": "beam", "startXmm": 0, "startYmm": 0, "startZmm": 0,
                   "endXmm": 1000, "endYmm": 0, "endZmm": 0,
                   "geometry": {"widthMm": 100, "heightMm": 160, "heightDirectionZ": 1}}],
    }


PROFILE = {"profile_id": "banya-prototype", "revision": "2", "catalog_version": "study", "index_centimm": 6300}


def result_envelope(request):
    return {**{key: request[key] for key in validator.IDENTITY}, "kind": "layout_result"}


def success(request):
    return {
        **result_envelope(request), "format": "fb-layout-codes/1", "status": "success", "lamellas": [],
        "warnings": [{"code": "REVIEW", "message": "Замечание", "source_ids": ["wall"]}],
        "blocks": [{"id": "c1:wall", "course_index": 1, "placement": {"origin_mm": [0, 0, 0]},
                    "length_mm": 640, "nominal_length_mm": 640, "width_mm": 193, "height_mm": 63,
                    "source_ids": ["wall"], "wall_ids": ["wall"]}],
    }


class ValidatorTest(unittest.TestCase):
    def test_coded_result_accepts_warning_and_negative_building_origin(self):
        request = validator.adapt(snapshot(), PROFILE)
        problems = validator.check_result(success(request), {"c1:wall"}, request, PROFILE["index_centimm"])
        self.assertEqual([], problems)

    def test_coded_result_checks_identity_parts_and_source_wall(self):
        request = validator.adapt(snapshot(), PROFILE)
        result = success(request)
        result["request_id"] = "another-request"
        result["lamellas"] = [{"id": "lamella"}]
        result["blocks"][0]["wall_ids"] = ["another-wall"]
        result["blocks"][0]["placement"]["origin_mm"][2] = -63
        problems = validator.check_result(result, {"another-part"}, request, PROFILE["index_centimm"])
        for target in ("request_id", "lamellas", "набор блоков", "исходными стенами", "венцом"):
            with self.subTest(target=target):
                self.assertTrue(any(target in message for message in problems))

    def test_snapshot_checks_metadata_and_unique_guids(self):
        source = snapshot()
        observed = {**source, "snapshot_hash": "b" * 64}
        source["beams"].append({"guid": "wall"})
        problems = validator.check_snapshot(source, observed)
        for target in ("snapshot_hash", "selected_count", "GUID"):
            with self.subTest(target=target):
                self.assertTrue(any(target in message for message in problems))

    def test_only_top_level_candidate_timing_is_ignored(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "output.json"
            path.write_text('{"elapsed_ms":1,"blocks":[{"elapsed_ms":3}]}', encoding="utf-8")
            _, first_result = validator.read_output(path, [])
            _, first_candidate = validator.read_output(path, [], ignore_elapsed=True)
            path.write_text('{"elapsed_ms":2,"blocks":[{"elapsed_ms":3}]}', encoding="utf-8")
            _, second_result = validator.read_output(path, [])
            _, second_candidate = validator.read_output(path, [], ignore_elapsed=True)
            self.assertNotEqual(first_result, second_result)
            self.assertEqual(first_candidate, second_candidate)
            path.write_text('{"elapsed_ms":2,"blocks":[{"elapsed_ms":4}]}', encoding="utf-8")
            _, third_candidate = validator.read_output(path, [], ignore_elapsed=True)
            self.assertNotEqual(first_candidate, third_candidate)

    def test_failure_preserves_result_and_candidate_diagnostics(self):
        request = validator.adapt(snapshot(), PROFILE)
        result_diagnostic = {"code": "NODE_CUT_CROSSES_SPLIT", "message": "Граница реза", "source_ids": ["part"]}
        candidate_diagnostic = {"code": "NODE_CUT_CROSSES_SPLIT", "message": "Граница реза", "source_id": "part"}

        def process_result(args, **_kwargs):
            result = {**result_envelope(request), "status": "failure", "format": "fb-layout/1",
                      "diagnostics": [result_diagnostic]}
            candidate = {"blocks": [], "diagnostics": [candidate_diagnostic], "elapsed_ms": 12}
            Path(args[args.index("--result") + 1]).write_text(json.dumps(result), encoding="utf-8")
            Path(args[args.index("--candidate") + 1]).write_text(json.dumps(candidate), encoding="utf-8")
            process = MagicMock()
            process.__enter__.return_value = process
            process.communicate.return_value = b"", b""
            process.returncode = 1
            return process

        with tempfile.TemporaryDirectory() as temp, \
             patch.object(validator.subprocess, "Popen", side_effect=process_result), \
             patch.object(validator, "peak_working_set_bytes", return_value=None):
            run = validator.run_once(Path("fb-layout"), Path("profile"), Path(temp), request, 6300)
        self.assertEqual("failure", run["status"])
        self.assertEqual(1, run["exit_code"])
        self.assertEqual([result_diagnostic], run["diagnostics"])
        self.assertEqual([candidate_diagnostic], run["candidate_diagnostics"])
        self.assertEqual(12, run["layout_ms"])
        self.assertEqual(2, len(run["problems"]))

    def test_project_writes_full_request_and_compares_both_artifacts(self):
        source = snapshot()
        observed = dict(source, observed_blocks=[{"guid": "old-java"}])
        outputs = iter([("result1", "candidate1"), ("result2", "candidate1"), ("result1", "candidate2")])

        def run_once(_binary, _profile, directory, request, course_centimm):
            self.assertEqual("blocks_layout_request", request["kind"])
            self.assertEqual({"mode": "full"}, request["scope"])
            self.assertEqual("banya-prototype", request["profile"]["id"])
            self.assertEqual(["wall", "opening", "beam"],
                             [rows[0]["id"] for rows in request["model"].values()])
            self.assertEqual(request, json.loads((directory.parent / "request.json").read_text(encoding="utf-8")))
            self.assertEqual(PROFILE["index_centimm"], course_centimm)
            result_hash, candidate_hash = next(outputs)
            return {"result_sha256": result_hash, "candidate_sha256": candidate_hash, "problems": []}

        with patch.object(validator, "read_json", side_effect=[source, observed]), \
             patch.object(validator, "run_once", side_effect=run_once):
            report = validator.run_project("dom", Path("fb-layout"), Path("profile"), PROFILE, 3)
        self.assertEqual(1, report["observed_blocks_characterization"])
        self.assertEqual(3, len(report["runs"]))
        self.assertEqual([], report["runs"][0]["problems"])
        self.assertIn("результат", report["runs"][1]["problems"][0])
        self.assertIn("кандидат", report["runs"][2]["problems"][0])


if __name__ == "__main__":
    unittest.main()
