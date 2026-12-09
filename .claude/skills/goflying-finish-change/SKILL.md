---
name: goflying-finish-change
description: Checklist for finishing a change in goflying (the AHRS and IMU/baro driver library behind stratux and the RB-01 "roastbeef") before reporting it done, committing or pushing. Covers the make check gate that CI runs, the known-failing list, coverage, the roastbeef development process (issue first, one commit per step naming #N, push to stratux_master, update the issue), cross-repo API flags and how to report what was and was not verified. Use at the end of any code task in this repo, whenever the owner asks to commit, push, open an issue or "follow the process", and when CI is red but the local tree is green.
---

# Finishing a change in goflying

The process is roastbeef's, `../roastbeef/docs/certification/development-process.md`:
**Requirement → Architecture → Implementation → Automation test → Hardware check → Deploy.**
Agents don't commit, push, tag or open issues unless the owner asks. When asked: issue first,
one commit per step naming `#N`, and `make check` green at **every** commit.

## 0. Toolchain

```sh
export PATH=$PATH:/usr/local/bin:/usr/local/go/bin   # go is not on the non-login PATH
```

The `GOPATH and GOROOT are the same directory` warning on every call is harmless.

## 1. Gate

```sh
make check      # fmt (GOFMT_PKGS) · vet -composites=false · build · arm64+arm cross · test + coverage
make cover      # per-function coverage from coverage.out
make race       # NOT in the gate until #8 is fixed: expect the IMU readSensors race
```

- CI (`.github/workflows/ci.yml`) runs exactly `make check` with Go 1.27.3, the pin in roastbeef's Dockerfile.
- **Known failing** tests are listed by name in `KNOWN_FAILING` in the Makefile, each with its
  issue. Never add one to get past the gate without opening an issue for it, and remove the entry
  in the commit that fixes the test.
- gofmt is gated only on `GOFMT_PKGS`. Most files predate current gofmt. **Don't reformat a file
  as a side effect.** Format a package in a commit of its own, then add it to the list.
- Go test files must stay gofmt-clean, even in ungated packages.
- `ahrs` tests take about 25 s. The driver tests use real tickers (2–4 s).
- To be sure a commit passes on its own (untracked files can hide a failure):
  ```sh
  WT=$(mktemp -d)/wt; git worktree add "$WT" HEAD
  (cd "$WT" && make check); git worktree remove --force "$WT"
  ```

## 2. Tests and coverage

- New behaviour gets a test in the same issue. Drivers are tested on a fake `embd.I2CBus` (see
  the skill `goflying-sensor-driver`), and `ahrs` math against `sim/` or analytic cases.
- Check that the test fails without the fix: revert the line, run it, restore it.
- Report coverage before and after for the packages touched (`go test -cover ./pkg/`, or the
  `make check` output). The baseline on 2026-12-09 was 55.1% in total: ahrs 84%, mpu9250 59%,
  icm20948 60%, bmp280 10%, and 0% for ahrsweb, gdl90Listener and sim.
- Hardware tests (the `*/test/read_*.go` programs, `TestBMP280Setup`) can't run here. Say so.

## 3. Cross-repo API

stratux and roastbeef (`../roastbeef`, which develops against this checkout through `go.work`)
consume `ahrs.AHRSProvider`, `MPUData`, `BMPData`, the `NewXXX` constructors and the
`/etc/*cal.json` schema. Classify every change as additive, breaking or none, and say which in
the issue's "Certification impact". For a breaking change, also check that roastbeef builds:
`cd ../roastbeef && go build ./main/ ./sensors/`.

## 4. Issue → commits → push

```sh
git log --oneline -5; git status --short     # the owner commits mid-session: look first
gh issue create -R xiaprojects/goflying --label enhancement|bug|documentation \
  --title "<what the library must do>" --body-file /path/issue.md
```

- The body has five sections: Requirement / Acceptance criteria / Certification impact /
  Architecture / Process (checklist). Use the template in the roastbeef process doc.
- Commits are `<Area>: implementation #N`, `<Area>: tests #N` (and `… requirements and design
  #N` when there is a design step). Stage by path, **never `git add -A`**. Unrelated work gets its
  own issue.
- If an implementation commit can't pass the gate without its tests, merge the two commits and say so on the issue.
- Push straight to `stratux_master` (no branch protection yet), then:
  ```sh
  gh run list -R xiaprojects/goflying -L 1; gh run watch <id> -R xiaprojects/goflying --exit-status
  ```
- Then update the issue: tick the steps done (`gh issue edit N --body-file`), and comment with the
  commit hashes, the CI run link and the coverage numbers. **Leave it open** until the hardware
  check (bench RB-01 / flight on I-RVDX) and the deploy (roastbeef picks up the revision).
- `gh issue view` can fail on the Projects (classic) deprecation. Use `--json body,comments`.
- End commit messages with the attribution line that the session asks for.

## 5. Report

State what was verified and how (gate, test counts, coverage, mutation check) and what was not
(hardware, flight). Say which edits are committed or pushed, and which are still uncommitted.
Update the matching memory file with absolute dates.
