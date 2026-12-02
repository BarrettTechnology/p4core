"""p4core.licensing — the third-party notices the app builds ship.

  notices    THIRD-PARTY-NOTICES.txt from what a PyInstaller build bundled
  reviewed   reviewed.toml: every bundled component and the licence it was
             reviewed under; a new component or a disallowed licence fails
             the build

Run it with the build's python after PyInstaller (the build scripts do):

    python -m p4core.licensing --workpath build/PuckUtilityApp \\
        --app "Puck Utility 1.4.2" --out <bundle>/THIRD-PARTY-NOTICES.txt

``--draft`` prints reviewed.toml entries for components it has not seen.
"""
