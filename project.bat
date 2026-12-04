@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "ERRORLEVEL="
for /f "tokens=2 delims=:" %%P in ('chcp') do set "_fb_codepage=%%P"
chcp 65001 >nul
set "_fb_status=1"
pushd "%~dp0" || goto :directory_error

set "_fb_status=0"
set "_fb_target=target"
if defined CARGO_BUILD_TARGET_DIR set "_fb_target=%CARGO_BUILD_TARGET_DIR%"
if defined CARGO_TARGET_DIR set "_fb_target=%CARGO_TARGET_DIR%"
set "_fb_release=%_fb_target%\release\fb-layout.exe"
if defined CARGO_BUILD_TARGET set "_fb_release=%_fb_target%\%CARGO_BUILD_TARGET%\release\fb-layout.exe"

set "_fb_menu="
if "%~1"=="" goto :menu
if not "%~2"=="" goto :usage
set "_fb_action="
for %%A in (build test bench) do if /i "%~1"=="%%A" set "_fb_action=%%A"
if not defined _fb_action goto :usage

:run
call :%_fb_action%
set "_fb_status=%errorlevel%"
if not defined _fb_menu goto :done
if not "%_fb_status%"=="0" >&2 echo(Действие завершилось с кодом %_fb_status%.

:menu
set "_fb_menu=1"
echo(
echo(  1. Собрать готовую версию
echo(  2. Проверить проект
echo(  3. Замерить раскладку Ленинского
echo(  0. Выйти
echo(
choice /c 1230 /n /m "Выберите действие "
if errorlevel 255 goto :menu_error
if errorlevel 4 goto :done
if not errorlevel 1 goto :done
set "_fb_action=build"
if errorlevel 2 set "_fb_action=test"
if errorlevel 3 set "_fb_action=bench"
goto :run

:build
call :need_cargo
if errorlevel 1 exit /b %errorlevel%
echo(Сборка готовой версии FB Layout
cargo build --release --locked
if errorlevel 1 exit /b %errorlevel%
echo(Сборка завершена.
exit /b 0

:test
set "_fb_test_status=0"
call :need_cargo
if not errorlevel 1 goto :rust_checks
call :record_check "Проверки Rust" %errorlevel%
goto :python_checks

:rust_checks
echo(Тесты Rust
cargo test --locked
call :record_check "Тесты Rust" %errorlevel%
echo(Форматирование Rust
cargo fmt --all -- --check
call :record_check "Форматирование Rust" %errorlevel%
echo(Статический анализ Rust
cargo clippy --locked --all-targets -- -D warnings
call :record_check "Статический анализ Rust" %errorlevel%

:python_checks
echo(Тесты Python
call :test_python
call :record_check "Тесты Python" %errorlevel%
if "%_fb_test_status%"=="0" echo(Все проверки прошли.
exit /b %_fb_test_status%

:record_check
if "%~2"=="0" exit /b 0
if "%_fb_test_status%"=="0" set "_fb_test_status=%~2"
>&2 echo(Проверка "%~1" завершилась с кодом %~2.
exit /b 0

:test_python
call :need_python
if errorlevel 1 exit /b %errorlevel%
%_fb_python% -X utf8 -c "import jsonschema" >nul 2>&1
if not errorlevel 1 goto :run_python_tests
set "_fb_venv=%_fb_target%\python-tests"
set "_fb_venv_python=%_fb_venv%\Scripts\python.exe"
if exist "%_fb_venv_python%" goto :check_jsonschema
echo(Подготовка окружения Python для тестов
%_fb_python% -X utf8 -m venv "%_fb_venv%"
if errorlevel 1 exit /b %errorlevel%

:check_jsonschema
set _fb_python="%_fb_venv_python%"
%_fb_python% -X utf8 -c "import jsonschema" >nul 2>&1
if not errorlevel 1 goto :run_python_tests
%_fb_python% -X utf8 -m pip install jsonschema
if errorlevel 1 exit /b %errorlevel%

:run_python_tests
%_fb_python% -X utf8 -m unittest discover -s tests
exit /b %errorlevel%

:bench
call :need_python
if errorlevel 1 exit /b %errorlevel%
call :build
if errorlevel 1 exit /b %errorlevel%
echo(Замер раскладки Ленинского, по пять прогонов на снимок
%_fb_python% -X utf8 tools\validate_leninskoe.py --binary "%_fb_release%" --repeat 5 --save
exit /b %errorlevel%

:need_cargo
where cargo >nul 2>&1
if not errorlevel 1 exit /b 0
>&2 echo(Cargo недоступен. Добавьте установленный Rust в PATH.
exit /b 1

:need_python
set "_fb_python=python"
python -c "import sys; sys.exit(sys.version_info.major != 3)" >nul 2>&1
if not errorlevel 1 exit /b 0
set "_fb_python=py -3"
py -3 -c "import sys" >nul 2>&1
if not errorlevel 1 exit /b 0
>&2 echo(Python 3 недоступен. Добавьте установленный Python в PATH.
exit /b 1

:usage
>&2 echo(Используйте project.bat build, project.bat test или project.bat bench.
set "_fb_status=2"
goto :done

:menu_error
>&2 echo(Не удалось прочитать выбор меню.
set "_fb_status=1"
goto :done

:directory_error
>&2 echo(Не удалось открыть каталог проекта "%~dp0".
goto :exit

:done
popd
:exit
if defined _fb_codepage chcp %_fb_codepage% >nul
exit /b %_fb_status%
