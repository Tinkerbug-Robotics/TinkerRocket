"""The firmware's "-dirty" stamp and each flight's fw_dirty: one answer from git, and no build that changes it.

Every image's version names the commit it was built from, with "-dirty" when the checkout had uncommitted changes
(esp_app_desc.version, from each project's top-level CMakeLists.txt). The flight computer also writes the commit and
a dirty flag into every flight's settings (FW_GIT_SHA and FW_GIT_DIRTY, main.cpp). On 2026-12-30 a Tinker-Beetle
flight computer image built from a clean checkout had a clean version and logged fw_dirty in every flight. Its
settings flag asked git a second time, after project() had run the component manager, and the component manager had
just rewritten dependencies.lock from the ESP32-P4's target to the Beetle's ESP32-S3. The same rewrite stamped the
next image configured in that checkout "-dirty", the out computer's included, since each stamp looks at the whole
repository.

No host build runs the configure step and nothing in the firmware workflow reads either answer back, so these tests
read the sources: each project asks git once and all four ask the same way, the flight computer's settings take the
stamp's answer, and every lock file names the target of the builds that read it.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
PROJECTS = os.path.join(ROOT, "tinkerrocket-idf", "projects")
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
        assert cmake.count("COMMAND git diff --quiet HEAD --") == 1, project
        assert "diff-index" not in cmake, project
        # project() runs the component manager, which may write to the checkout
        assert cmake.index("COMMAND git diff --quiet HEAD --") < re.search(r"^project\(", cmake, re.M).start(), project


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
