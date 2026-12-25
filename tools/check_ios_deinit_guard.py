#!/usr/bin/env python3
"""Every iPhone app class that can be released needs `nonisolated deinit {}`.

The app builds with SWIFT_DEFAULT_ACTOR_ISOLATION = MainActor, for iOS 16 and
up. There a class with neither that guard nor a `deinit` of its own gets an
isolated deinit, and on iOS 26.2 and older an isolated deinit aborts when a
task-local value is bound on the main thread (swiftlang/swift#87316, #88036).
XCTest binds one around every test. So a hosted test that releases such a class
takes the whole test process down with "pointer being freed was not allocated",
and xcodebuild's log does not say which class it was. #734, #817, #937 and
#1634 each had to find out.

The compiler emits one symbol per isolated deinit, so a built app lists the
classes that lack the guard. This fails on every one that is not in ALLOWED.
An NSObject subclass is released another way and does not abort, but it is on
the list too: one rule for every class is easier to keep.

It also fails when a class in ALLOWED is not on the list. That keeps ALLOWED
current, and symbols it cannot find never read as a pass.

Run after a Debug build, on the app it made:

    python3 tools/check_ios_deinit_guard.py \\
        "<derived data>/Build/Products/Debug-iphonesimulator/Tinker Rocket.app"
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

# Classes that nothing releases while the app runs, so they may go without.
ALLOWED = {
    "FlightAnnouncer",      # owned by the dashboard, the root view
    "NetworkMonitor",       # a shared instance
    "CSVParser",            # static functions only, never instantiated
    # Xcode writes this one, in GeneratedAssetSymbols.swift, and never
    # instantiates it. It is private, so finding it also shows that the build
    # kept the symbols of private classes.
    "ResourceBundleClass",
}

ISOLATED_DEINIT = ".__isolated_deallocating_deinit"

ADD_THE_GUARD = """
  Add this to each class, or a `deinit` of its own if it has work to do there:

      nonisolated deinit {}

  Without it, a hosted test that releases the class aborts the whole test
  process on iOS 26.2 (docs/architecture/ios-app.md). A class that nothing
  releases while the app runs can go in ALLOWED in
  tools/check_ios_deinit_guard.py instead.
"""

NOT_ON_THE_LIST = """
  If it has a guard now, or is gone, take it out of ALLOWED in
  tools/check_ios_deinit_guard.py. If neither, the build is missing symbols,
  and this check cannot see every class.
"""


def xcrun(*command: str, stdin: str | None = None) -> str:
    try:
        return subprocess.run(["xcrun", *command], input=stdin, check=True,
                              stdout=subprocess.PIPE, text=True).stdout
    except (OSError, subprocess.CalledProcessError) as e:
        sys.exit(f"ERROR: could not read the app's symbols: {e}")


def isolated_deinits(app: Path) -> set[str]:
    """The classes in the built app that have an isolated deinit."""
    # A Debug build puts the app's code in the .debug.dylib and leaves a stub
    # as the executable; other builds have only the executable.
    binaries = [str(b) for b in (app / app.stem, app / f"{app.stem}.debug.dylib")
                if b.is_file()]
    if not binaries:
        sys.exit(f"ERROR: no built app at {app}, so nothing was checked. "
                 f"Build the app for Debug first.")
    symbols = xcrun("swift-demangle", "--simplified",
                    stdin=xcrun("nm", "-j", *binaries))
    return {s.removesuffix(ISOLATED_DEINIT) for s in symbols.splitlines()
            if s.endswith(ISOLATED_DEINIT)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("app", type=Path, help="the built Tinker Rocket.app")
    app = ap.parse_args().app

    found = isolated_deinits(app)
    if not found:
        sys.exit(f"ERROR: no class in {app} has an isolated deinit, not even "
                 f"the ones allowed to, so nothing was checked. The app has no "
                 f"symbols, or this Xcode names them differently.")

    if found == ALLOWED:
        print(f"OK -- the only classes without a deinit guard are the ones "
              f"allowed to go without: {', '.join(sorted(found))}")
        return 0
    for title, names, what_to_do in (
            ("no `nonisolated deinit {}` in", found - ALLOWED, ADD_THE_GUARD),
            ("in ALLOWED, but not on the app's list", ALLOWED - found,
             NOT_ON_THE_LIST)):
        if names:
            print(f"FAIL -- {title}:", file=sys.stderr)
            for name in sorted(names):
                print(f"  - {name}", file=sys.stderr)
            print(what_to_do, file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
