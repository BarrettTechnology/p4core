"""THIRD-PARTY-NOTICES.txt from what a PyInstaller build actually bundled.

Every file PyInstaller collected (COLLECT-00.toc) and every module in the
archive (PYZ-00.toc) is traced to the component it came from:

  py:<dist>     a package in the build venv (its RECORD lists the file)
  deb:<pkg>     a system library (dpkg -S; Linux builds only)
  local:<name>  a library the builder image builds itself (reviewed.toml
                lists its paths, version and licence file)
  python        the CPython runtime and standard library
  pyinstaller   the bootloader (the app executable)
  own code      the app's repo (the app, p4core, p4sysid), also when they are
                pip-installed in the build venv: Barrett's LICENSE

Each component must be in reviewed.toml with the licence it was reviewed
under. The build fails on a component that is not, on a licence text that
cannot be found, and on a disallowed licence (GPL / AGPL without an
exception or a permissive alternative): the app is not GPL.
"""

import argparse
import ast
import importlib.metadata
import os
import re
import shutil
import subprocess
import sys
import textwrap
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
TEXTS = HERE / "texts"
REVIEWED = HERE / "reviewed.toml"
WIDTH = 79

# Licence ids whose full text goes in the appendix (texts/<id>.txt) when a
# component's licence names them; LGPL-3.0 builds on the GPL-3.0 text.
APPENDIX = {
    "Apache-2.0": ["Apache-2.0"],
    "GPL-2.0": ["GPL-2.0"],
    "GPL-3.0": ["GPL-3.0"],
    "LGPL-2.0": ["LGPL-2.0"],
    "LGPL-2.1": ["LGPL-2.1"],
    "LGPL-3.0": ["LGPL-3.0", "GPL-3.0"],
    "MPL-2.0": ["MPL-2.0"],
}
# Debian copyright files point at /usr/share/common-licenses/<name>.
# (texts/ holds Ubuntu 20.04's copies; "GPL" and "LGPL" are links to the latest.)
COMMON_LICENSES = {
    "Apache-2.0": "Apache-2.0", "Artistic": "Artistic", "BSD": "BSD",
    "CC0-1.0": "CC0-1.0", "GFDL": "GFDL-1.3", "GFDL-1.2": "GFDL-1.2",
    "GFDL-1.3": "GFDL-1.3", "GPL": "GPL-3.0", "GPL-1": "GPL-1", "GPL-2": "GPL-2.0",
    "GPL-3": "GPL-3.0", "LGPL": "LGPL-3.0", "LGPL-2": "LGPL-2.0",
    "LGPL-2.1": "LGPL-2.1", "LGPL-3": "LGPL-3.0", "MPL-1.1": "MPL-1.1",
    "MPL-2.0": "MPL-2.0",
}
LICENCE_FILE = re.compile(r"(LICEN[CS]E|COPYING|NOTICE|AUTHORS)", re.I)


class NoticeError(Exception):
    pass


# --- what the build bundled ------------------------------------------------

def read_toc(path):
    return ast.literal_eval(Path(path).read_text())


def bundled_sources(workpath):
    """Source path of every bundled file and archived module."""
    workpath = Path(workpath)
    collects = sorted(workpath.glob("COLLECT-*.toc"))
    if not collects:
        raise NoticeError(f"no COLLECT-*.toc in {workpath}: not a PyInstaller --onedir work folder")
    sources = set()
    for toc in collects:
        for dest, src, kind in read_toc(toc)[0]:
            if kind != "SYMLINK" and src:
                sources.add(src)
    for toc in sorted(workpath.glob("PYZ-*.toc")):
        for name, src, kind in read_toc(toc)[1]:
            if src and src != "-":
                sources.add(src)
    return sources


def norm(p):
    return os.path.normcase(os.path.abspath(p))


def under(path, root):
    root = norm(root)
    return path == root or path.startswith(root.rstrip(os.sep) + os.sep)


class Tracer:
    """Maps a bundled file to its component."""

    def __init__(self, workpath, repo, components):
        self.workpath = norm(workpath)
        self.local = [(norm(p), name) for name, e in components.items()
                      if name.startswith("local:") for p in e["paths"]]
        self.repo = norm(repo)
        # The app and the libraries, when pip-installed into the build venv
        # (the Windows build) rather than imported from the repo: own code too.
        self.own = {"p4core", "p4sysid"}
        pyproject = Path(repo) / "pyproject.toml"
        if pyproject.is_file():
            name = tomllib.loads(pyproject.read_text()).get("project", {}).get("name")
            if name:
                self.own.add(canonical(name))
        self.python_root = norm(sys.base_prefix)
        self.dist_files = {}
        self.dists = {}
        for dist in importlib.metadata.distributions():
            name = canonical(dist.metadata["Name"])
            if name in self.dists:
                continue
            self.dists[name] = dist
            for f in dist.files or ():
                self.dist_files[norm(dist.locate_file(f))] = name
        self.dpkg = shutil.which("dpkg")

    def component(self, src):
        p = norm(src)
        if p in self.dist_files:
            dist = self.dist_files[p]
            return None if dist in self.own else "py:" + dist
        if under(p, self.workpath):
            # the bootloader is the app executable; base_library.zip is stdlib
            return "python" if p.endswith("base_library.zip") else "pyinstaller"
        if under(p, self.python_root):
            return "python"
        if under(p, self.repo):
            return None                                     # own code
        for prefix, name in self.local:
            if p.startswith(prefix):
                return name
        if self.dpkg:
            pkg = self.deb_package(src)
            if pkg:
                return "deb:" + pkg
        raise NoticeError(f"cannot tell which component bundled {src}")

    def deb_package(self, path):
        candidates = [path, os.path.realpath(path)]
        if path.startswith("/lib/"):
            candidates.append("/usr" + path)
        elif path.startswith("/usr/lib/"):
            candidates.append(path[4:])
        for c in candidates:
            r = subprocess.run(["dpkg", "-S", c], capture_output=True, text=True)
            if r.returncode == 0:
                return r.stdout.split(":", 1)[0].strip()
        return None


def canonical(name):
    return re.sub(r"[-_.]+", "-", name).lower()


# --- per-component facts ---------------------------------------------------

def deb_info(pkg):
    fmt = "${Version}\t${source:Package}\t${source:Version}"
    out = subprocess.run(["dpkg-query", "-W", "-f", fmt, pkg],
                         capture_output=True, text=True, check=True).stdout
    version, src, src_version = out.split("\t")
    copyright = Path("/usr/share/doc") / pkg / "copyright"
    if not copyright.is_file():
        raise NoticeError(f"deb:{pkg}: no {copyright}")
    return version, src, src_version, copyright.read_text(errors="replace")


def dist_texts(dist):
    texts = []
    for f in dist.files or ():
        parts = Path(str(f)).parts
        if parts and parts[0].endswith(".dist-info") and LICENCE_FILE.search(parts[-1]):
            texts.append(("/".join(parts[1:]), dist.locate_file(f).read_text(errors="replace")))
    return texts


def python_licence():
    for c in (Path(sys.base_prefix) / "lib" / f"python{sys.version_info.major}.{sys.version_info.minor}" / "LICENSE.txt",
              Path(sys.base_prefix) / "LICENSE.txt"):
        if c.is_file():
            return c.read_text(errors="replace")
    raise NoticeError(f"no CPython LICENSE.txt under {sys.base_prefix}")


def pyinstaller_texts(tracer):
    dist = tracer.dists.get("pyinstaller")
    if dist is None:
        raise NoticeError("PyInstaller is not installed in the build python")
    return dist.version, dist_texts(dist)


def licence_ids(expr):
    """The base licence ids an SPDX-ish expression names."""
    ids = set()
    for tok in re.findall(r"[A-Za-z0-9.+-]+", expr):
        base = re.sub(r"(-only|-or-later|\+)$", "", tok)
        if base in APPENDIX:
            ids.add(base)
    return ids


def disallowed(expr, deny):
    """True when every alternative of the expression has a denied term."""
    def bad(term):
        if " WITH " in term:
            return False
        tok = term.strip("() ")
        return any(re.fullmatch(d, tok) for d in deny)
    alternatives = re.split(r"\s+OR\s+", expr)
    return all(any(bad(t) for t in re.split(r"\s+AND\s+", alt)) for alt in alternatives)


def draft_licence(text):
    """A first guess for --draft; the reviewer settles it."""
    found = []
    for m in re.finditer(r"^License:\s*(.+)$", text, re.M):
        for t in re.split(r"\s+(?:or|and|OR|AND)\s+|,\s*", m.group(1)):
            t = t.strip()
            if t and t not in found:
                found.append(t)
    if found:
        return " AND ".join(found[:6])
    for pat, name in ((r"Lesser General Public", "LGPL"), (r"Library General Public", "LGPL-2.0"),
                      (r"General Public License", "GPL"), (r"MIT", "MIT"), (r"BSD", "BSD")):
        if re.search(pat, text):
            return name
    return "?"


# --- the notices file ------------------------------------------------------

def rule(ch="="):
    return ch * WIDTH


def wrap(s):
    return "\n".join(textwrap.fill(p, WIDTH) if p.strip() else "" for p in s.split("\n"))


def build(workpath, repo, app, licence_file, reviewed_path=REVIEWED, draft=False):
    reviewed = tomllib.loads(Path(reviewed_path).read_text())
    deny = reviewed["deny"]
    known = reviewed["components"]
    tracer = Tracer(workpath, repo, known)

    comps = set()
    for src in bundled_sources(workpath):
        c = tracer.component(src)
        if c:
            comps.add(c)

    errors, new = [], []
    for c in sorted(comps):
        entry = known.get(c)
        if entry is None:
            new.append(c)
            continue
        if disallowed(entry["licence"], deny):
            errors.append(f"{c}: licence {entry['licence']} is not allowed in the apps")
    if draft:
        print_draft(new)
        return None
    if new:
        errors.append("not reviewed yet (add to p4core/licensing/reviewed.toml; "
                      "--draft prints entries): " + ", ".join(new))
    if errors:
        raise NoticeError("\n  ".join(["third-party notices:"] + errors))

    sections, summary, sources, appendix = [], [], [], set()
    for c in sorted(comps, key=lambda c: (c != "python", c != "pyinstaller", c)):
        entry = known[c]
        expr = entry["licence"]
        appendix |= licence_ids(expr)
        name, version, texts = c, "", []
        if c == "python":
            name, version = "Python (CPython)", sys.version.split()[0]
            texts = [("LICENSE.txt", python_licence())]
            for inc in reviewed.get("python", {}).get("includes", []):
                if inc.get("platform", sys.platform) != sys.platform:
                    continue
                texts.append((f"{inc['name']} (linked into the Python runtime): {inc['licence']}",
                              included_text(inc)))
                appendix |= licence_ids(inc["licence"])
        elif c == "pyinstaller":
            name = "PyInstaller bootloader"
            version, texts = pyinstaller_texts(tracer)
        elif c.startswith("py:"):
            dist = tracer.dists[c[3:]]
            name, version = dist.metadata["Name"], dist.version
            texts = dist_texts(dist)
            if "LGPL" in expr:
                sources.append(f"{name} {version}: https://pypi.org/project/{name}/{version}/#files")
        elif c.startswith("local:"):
            name, version = c[6:], entry["version"]
            texts = [("copyright", Path(entry["copyright"]).read_text(errors="replace"))]
        elif c.startswith("deb:"):
            pkg = c[4:]
            version, src, src_version, copyright = deb_info(pkg)
            name = pkg
            texts = [("copyright (Debian)", copyright)]
            for ref in re.findall(r"/usr/share/common-licenses/([A-Za-z0-9+-]+(?:\.[0-9]+)?)", copyright):
                if ref not in COMMON_LICENSES:
                    raise NoticeError(f"{c}: refers to unknown common licence {ref}")
                appendix |= set(APPENDIX.get(COMMON_LICENSES[ref], [COMMON_LICENSES[ref]]))
            if "LGPL" in expr or "GPL" in expr:
                sources.append(f"{pkg} {version} (source package {src} {src_version}): "
                               f"https://launchpad.net/ubuntu/+source/{src}/{src_version}")
        for extra in entry.get("texts", []):
            texts.append((extra, (TEXTS / extra).read_text()))
        if not texts:
            raise NoticeError(f"{c}: no licence text found (add texts = [...] in reviewed.toml)")
        summary.append((name, version, expr))
        body = [rule("-"), f"{name} {version}".rstrip(), f"Licence: {expr}"]
        if entry.get("note"):
            body.append(wrap(entry["note"]))
        for title, text in texts:
            body += ["", f"--- {title} ---", "", text.rstrip()]
        sections.append("\n".join(body))

    appendix_ids = set()
    for i in appendix:
        appendix_ids |= set(APPENDIX.get(i, [i]))
    out = [rule(), f"{app}: third-party software notices", rule(), ""]
    out.append(wrap(
        f"{app} is Copyright (c) {reviewed['copyright']} and is licensed under the "
        "terms below (also in the LICENSE file beside this one). It includes the "
        "third-party software listed after it, each under its own licence. Those "
        "licences, not Barrett's, apply to those components."))
    out += ["", Path(licence_file).read_text().rstrip(), "", rule(), "Components", rule(), ""]
    w = max(len(n) for n, _, _ in summary)
    for n, v, e in summary:
        out.append(f"{n:<{w}}  {v:<22}  {e}")
    if sources:
        out += ["", rule(), "Source code for the LGPL components", rule(), ""]
        out.append(wrap(
            "These components are licensed under the GNU Lesser General Public "
            "License (or GPL / LGPL dual licences) and are included as separate "
            "shared libraries or packages: you may replace them with modified "
            "versions. Their complete corresponding source code is available "
            "at the addresses below. For three years from the date you received "
            f"this software, {reviewed['offer']['holder']} will also provide "
            "a copy of that source code on request, for no more than the cost of "
            f"shipping it: write to {reviewed['offer']['contact']}."))
        out.append("")
        out += sorted(sources)
    out += ["", rule(), "Licence texts", rule(), ""]
    out += sections
    if appendix_ids:
        out += ["", rule(), "Appendix: full licence texts referred to above", rule()]
        for i in sorted(appendix_ids):
            out += ["", rule("-"), i, rule("-"), "", (TEXTS / f"{i}.txt").read_text().rstrip()]
    return "\n".join(out) + "\n", summary


def included_text(inc):
    if "text" in inc:
        return (TEXTS / inc["text"]).read_text()
    if "deb" in inc:
        p = Path("/usr/share/doc") / inc["deb"] / "copyright"
        if p.is_file():
            return p.read_text(errors="replace")
        if "fallback" in inc:
            return (TEXTS / inc["fallback"]).read_text()
        raise NoticeError(f"{inc['name']}: no {p} and no fallback text")
    return ""


def print_draft(new):
    if not new:
        print("# every bundled component is already reviewed")
        return
    for c in new:
        guess = "?"
        if c.startswith("deb:"):
            try:
                guess = draft_licence(deb_info(c[4:])[3])
            except Exception as e:                       # noqa: BLE001
                guess = f"? ({e})"
        elif c.startswith("py:"):
            d = importlib.metadata.distribution(c[3:])
            guess = d.metadata.get("License-Expression") or d.metadata.get("License") or "?"
            guess = guess.splitlines()[0][:80]
        print(f'[components."{c}"]\nlicence = "{guess}"\n')


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m p4core.licensing", description=__doc__.split("\n")[0])
    ap.add_argument("--workpath", required=True, help="PyInstaller work folder (has COLLECT-00.toc)")
    ap.add_argument("--app", required=True, help='name and version, e.g. "Puck Utility 1.4.2"')
    ap.add_argument("--repo", default=".", help="the app's repo (its files are Barrett's)")
    ap.add_argument("--license", default="LICENSE", help="Barrett's licence file")
    ap.add_argument("--out", help="the notices file to write")
    ap.add_argument("--reviewed", default=str(REVIEWED))
    ap.add_argument("--draft", action="store_true", help="print reviewed.toml entries for new components")
    a = ap.parse_args(argv)
    try:
        result = build(a.workpath, a.repo, a.app, a.license, a.reviewed, a.draft)
    except NoticeError as e:
        sys.exit(f"ERROR: {e}")
    if result is None:
        return
    text, summary = result
    if a.out:
        Path(a.out).write_text(text, encoding="utf-8")
        print(f"Wrote {a.out}: {len(summary)} components")
    else:
        sys.stdout.write(text)
