"""The firmware's "-dirty" stamp and each flight's fw_dirty: one answer from git, and no build that changes it.

Every image's version names the commit it was built from, with "-dirty" when a tracked file under tinkerrocket-idf
differed from that commit (esp_app_desc.version, from each project's top-level CMakeLists.txt). The flight computer
also writes the commit and a dirty flag into every flight's settings (FW_GIT_SHA and FW_GIT_DIRTY, main.cpp). On
2026-12-30 a Tinker-Beetle flight computer image built from a clean checkout had a clean version and logged fw_dirty
in every flight. Its settings flag asked git a second time, after project() had run the component manager, and the
component manager had just rewritten dependencies.lock from the ESP32-P4's target to the Beetle's ESP32-S3. The same
rewrite stamped the next image configured in that checkout "-dirty", the out computer's included, since each stamp
then looked at the whole repository.

No host build runs the configure step, so these tests read the sources: each project asks git once and all four ask
the same way, about the folder that holds everything an image is built from; the flight computer's settings take the
stamp's answer; every lock file names the target of the builds that read it; and no bench tool's lock is tracked.
The firmware workflow reads both answers back after each build. Its step is run here against a small repository,
since nothing else would show that it fails when it should.
"""
import os
import re
import shutil
import subprocess

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
PROJECTS = os.path.join(IDF, "projects")
WORKFLOW = os.path.join(ROOT, ".github", "workflows", "firmware-build.yml")
# What every stamp asks git: is any tracked file under tinkerrocket-idf (../.. from a project's folder) changed?
ASK = "COMMAND git diff --quiet HEAD -- ../..\n    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}\n"
FC = os.path.join(PROJECTS, "flight_computer")
# The projects whose images carry a version stamp.
STAMPED = ("flight_computer", "out_computer", "base_station", "radio_board")


def read(*parts):
    with open(os.path.join(*parts)) as fh:
        return fh.read()


def code(text):
    """A CMake or sdkconfig file without its comment lines."""
    return "\n".join(ln for ln in text.splitlines() if not ln.lstrip().startswith("#"))


def target_of_lock(text):
    return re.search(r"^target: (\w+)$", text, re.M).group(1)


def target_of_defaults(text):
    """The chip target an sdkconfig defaults file sets, or None."""
    m = re.search(r'^CONFIG_IDF_TARGET="(\w+)"$', code(text), re.M)
    return m.group(1) if m else None


def test_every_stamp_asks_git_the_same_way_before_the_component_manager_runs():
    for project in STAMPED:
        cmake = code(read(PROJECTS, project, "CMakeLists.txt"))
        # `git diff`, which compares content: `git diff-index` calls a file that was only written back changed
        assert cmake.count(ASK) == 1, project
        assert cmake.count("COMMAND git diff") == 1, project
        assert "diff-index" not in cmake, project
        # project() runs the component manager, which may write to the checkout
        assert cmake.index(ASK) < re.search(r"^project\(", cmake, re.M).start(), project
        # ../.. from the folder git runs in is tinkerrocket-idf
        assert os.path.samefile(os.path.join(PROJECTS, project, "..", ".."), IDF), project


def cmake_files():
    """Every CMakeLists.txt and .cmake file under tinkerrocket-idf that is not a build's output."""
    for folder, subs, names in os.walk(IDF):
        subs[:] = [d for d in subs if not d.startswith("build") and d != "managed_components"]
        for name in names:
            if name == "CMakeLists.txt" or name.endswith(".cmake"):
                yield os.path.join(folder, name)


def test_no_firmware_build_names_a_folder_outside_the_one_git_is_asked_about():
    """The stamp says nothing about files outside tinkerrocket-idf, so no image may be built from one. A source list
    or an include folder that climbs out of it would compile a file whose changes no stamp reports. (A relative
    #include in a source file could do the same and is not looked for here.)"""
    seen = 0
    for path in cmake_files():
        depth = len(os.path.relpath(os.path.dirname(path), IDF).split(os.sep))
        if os.path.dirname(path) == IDF:
            depth = 0
        for climb in re.findall(r"\.\.(?:/\.\.)*", code(read(path))):
            seen += 1
            assert climb.count("..") <= depth, f"{os.path.relpath(path, ROOT)} climbs out of tinkerrocket-idf: {climb}"
    # the projects do reach their shared components this way, so the search finds something
    assert seen > 4
    for project in STAMPED:
        assert 'set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components")' in code(
            read(PROJECTS, project, "CMakeLists.txt")), project


def test_the_flight_settings_take_the_stamps_answer():
    top = code(read(FC, "CMakeLists.txt"))
    # the commit is kept as it was before "-dirty" goes on it, and the flag is set where the stamp gets its "-dirty"
    assert top.index('set(TR_FW_GIT_SHA "${TR_GIT_SHA}")') < top.index('set(TR_GIT_SHA "${TR_GIT_SHA}-dirty")')
    assert re.search(
        r'if\(TR_GIT_DIRTY_CODE EQUAL 0\)\s*'
        r'set\(TR_FW_GIT_DIRTY 0\)\s*'
        r'else\(\)\s*'
        r'set\(TR_FW_GIT_DIRTY 1\)\s*'
        r'set\(TR_GIT_SHA "\$\{TR_GIT_SHA\}-dirty"\)\s*'
        r'endif\(\)', top)
    main = code(read(FC, "main", "CMakeLists.txt"))
    assert 'FW_GIT_SHA="${TR_FW_GIT_SHA}"' in main
    assert "FW_GIT_DIRTY=${TR_FW_GIT_DIRTY}" in main
    # and main/CMakeLists.txt, which runs after the component manager, never asks git itself
    assert not re.search(r"\bgit\b", main)


def test_the_beetles_flight_computer_reads_a_lock_of_its_own():
    top = code(read(FC, "CMakeLists.txt"))
    # a build property, so only once project.cmake is in, and it has to be set before project() reads it
    assert re.search(
        r'include\(\$ENV\{IDF_PATH\}/tools/cmake/project\.cmake\)\s*'
        r'if\(TR_BOARD_M2\)\s*'
        r'idf_build_set_property\(DEPENDENCIES_LOCK "dependencies\.lock\.esp32s3"\)\s*'
        r'endif\(\)\s*'
        r'project\(flight_computer\)', top)
    # no other build is pointed at another lock
    assert top.count("DEPENDENCIES_LOCK") == 1


def test_the_two_flight_computer_locks_pin_the_same_versions():
    p4 = read(FC, "dependencies.lock").splitlines()
    s3 = read(FC, "dependencies.lock.esp32s3").splitlines()
    assert [ln for ln in p4 if not ln.startswith("target:")] == [ln for ln in s3 if not ln.startswith("target:")]
    assert "target: esp32p4" in p4 and "target: esp32s3" in s3


def test_every_lock_names_the_target_of_the_builds_that_read_it():
    """The component manager writes the build's target into the lock at every configure, so a lock that names
    another target is a tracked file that the build changes."""
    for project in STAMPED:
        folder = os.path.join(PROJECTS, project)
        base = target_of_defaults(read(folder, "sdkconfig.defaults"))
        assert base is not None, project
        assert target_of_lock(read(folder, "dependencies.lock")) == base, project
        for name in sorted(os.listdir(folder)):
            if not name.startswith("sdkconfig.defaults."):
                continue
            target = target_of_defaults(read(folder, name))
            if target is None or target == base:
                continue
            # an overlay that changes the target needs a lock of its own, named for that target
            own = os.path.join(folder, "dependencies.lock." + target)
            assert os.path.exists(own), f"{project}: {name} builds for {target} and has no dependencies.lock.{target}"
            assert target_of_lock(read(own)) == target, project
    # the one overlay that does so today
    assert target_of_defaults(read(FC, "sdkconfig.defaults.m2")) == "esp32s3"


def test_no_bench_tools_lock_is_tracked():
    """The component manager writes a bench tool's lock at every configure, a failed one included. Four tools that no
    longer configure each rewrote a tracked lock that way, which stamped the next image -dirty."""
    ignore = read(IDF, ".gitignore").splitlines()
    assert "projects/bench/*/dependencies.lock" in ignore
    # only the bench tools': the released projects' locks are the record of what an image was built from
    assert [ln for ln in ignore if "dependencies.lock" in ln and not ln.startswith("#")] == [
        "projects/bench/*/dependencies.lock"]
    if shutil.which("git") is None:
        pytest.skip("no git")
    out = subprocess.run(["git", "ls-files", "--", "tinkerrocket-idf/projects"], cwd=ROOT,
                         capture_output=True, text=True)
    if out.returncode != 0:
        pytest.skip("not a git checkout")
    locks = sorted(ln for ln in out.stdout.splitlines() if "dependencies.lock" in ln)
    assert locks == sorted(
        [f"tinkerrocket-idf/projects/{p}/dependencies.lock" for p in STAMPED]
        + ["tinkerrocket-idf/projects/flight_computer/dependencies.lock.esp32s3"])


def workflow_steps():
    """The firmware workflow's steps as (name, text) pairs, in order, comments left out."""
    text = code(read(WORKFLOW))
    steps = text[text.index("\n    steps:\n"):]
    parts = re.split(r"\n      - ", steps)[1:]
    out = []
    for part in parts:
        m = re.match(r"name: ([^\n]+)", part)
        out.append((m.group(1) if m else part.splitlines()[0], part))
    return out


BUILD_STEP = "Build ${{ matrix.line }} ${{ matrix.project }} ${{ matrix.board }}"
GIT_STEP = "Let git read the checkout"
CHECK_STEP = "The build left the checkout as it found it, and the image is not stamped -dirty"


def run_block(step_text):
    """The shell script of a step's `run: |`."""
    lines = step_text.split("        run: |\n", 1)[1].splitlines()
    body = []
    for ln in lines:
        if ln.strip() and not ln.startswith("          "):
            break
        body.append(ln[10:])
    return "\n".join(body).rstrip() + "\n"


def test_every_firmware_job_checks_what_its_build_left_behind():
    steps = workflow_steps()
    names = [n for n, _ in steps]
    assert names.count(BUILD_STEP) == 1 and names.count(GIT_STEP) == 1 and names.count(CHECK_STEP) == 1
    # git is let in before the build, since the stamp is made when the build configures, and the check is the
    # build's next step
    assert names.index(GIT_STEP) < names.index(BUILD_STEP)
    assert names.index(CHECK_STEP) == names.index(BUILD_STEP) + 1
    by_name = dict(steps)
    # in every job: neither step is conditional, and the check cannot be passed over
    for name in (GIT_STEP, CHECK_STEP):
        assert not re.search(r"^\s+if:", by_name[name], re.M), name
        assert "continue-on-error" not in by_name[name], name
    assert 'git config --global --add safe.directory "$GITHUB_WORKSPACE"' in by_name[GIT_STEP]
    # it runs where the build ran, so the build folder it reads is the build's
    where = "working-directory: tinkerrocket-idf/projects/${{ matrix.path || matrix.project }}"
    assert where in by_name[BUILD_STEP] and where in by_name[CHECK_STEP]
    assert "shell: bash" in by_name[CHECK_STEP]


def _git(repo, *args):
    subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@example.invalid", *args], cwd=repo, check=True,
                   capture_output=True)


def _check(tmp_path, flags="-B build_x -DTR_BOARD_X=1", version="abc1234-m2+20261231-0000", build="build_x",
           after=None):
    """Run the workflow's check in a small repository shaped like the real one. Returns its exit code and output."""
    script = run_block(dict(workflow_steps())[CHECK_STEP])
    assert "${{ matrix.flags }}" in script
    script = script.replace("${{ matrix.flags }}", flags)
    assert "${{" not in script
    repo = tmp_path / "repo"
    project = repo / "tinkerrocket-idf" / "projects" / "thing"
    (project / "main").mkdir(parents=True)
    (project / "main" / "main.cpp").write_text("int x;\n")
    (project / "dependencies.lock").write_text("target: esp32p4\n")
    (repo / "tinkerrocket-idf" / ".gitignore").write_text("build/\nbuild_*/\nsdkconfig\n")
    _git(repo, "init", "-q")
    _git(repo, "add", ".")
    _git(repo, "commit", "-q", "-m", "x")
    # what a build leaves: its folder and sdkconfig, both ignored
    (project / "sdkconfig").write_text("CONFIG_X=y\n")
    if version is not None:
        (project / build).mkdir()
        (project / build / "project_description.json").write_text(
            '{\n    "version":            "1.3",\n    "project_name":       "thing",\n'
            f'    "project_version":    "{version}",\n    "project_path":       "/x"\n}}\n')
    if after:
        after(project)
    # as GitHub runs a `shell: bash` step
    done = subprocess.run(["bash", "--noprofile", "--norc", "-eo", "pipefail", "-c", script], cwd=project,
                          capture_output=True, text=True)
    return done.returncode, done.stdout + done.stderr


@pytest.mark.skipif(shutil.which("git") is None or shutil.which("bash") is None, reason="needs git and bash")
def test_the_workflows_check_passes_a_clean_build_and_fails_the_others(tmp_path_factory):
    def run(**kw):
        return _check(tmp_path_factory.mktemp("check"), **kw)

    # a build that left the checkout alone, and an image that names its commit
    rc, out = run()
    assert rc == 0, out
    assert "version: abc1234-m2+20261231-0000" in out
    # a job with no -B builds into build/
    rc, out = run(flags="-DTR_BOARD_X=1", build="build")
    assert rc == 0, out

    # the build rewrote a tracked file, as the M2's did with the P4's lock
    rc, out = run(after=lambda p: (p / "dependencies.lock").write_text("target: esp32s3\n"))
    assert rc != 0 and "dependencies.lock" in out, out
    # the build left a file that git sees
    rc, out = run(after=lambda p: (p / "stray.lock").write_text("x\n"))
    assert rc != 0 and "stray.lock" in out, out
    # the build deleted a tracked file
    rc, out = run(after=lambda p: (p / "dependencies.lock").unlink())
    assert rc != 0, out

    # the image's stamp: dirty, no commit, or none to read
    for version in ("abc1234-dirty-m2+20261231-0000", "unknown-dirty-m2+20261231-0000", "unknown-m2+20261231-0000",
                    ""):
        rc, out = run(version=version)
        assert rc != 0, (version, out)
    rc, out = run(version=None)
    assert rc != 0, out
