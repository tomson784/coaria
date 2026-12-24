# Contributing to COARIA

English | [日本語](CONTRIBUTING.ja.md)

Thank you for your interest in COARIA. Contributions are welcome through fork and pull request.

- **License.** COARIA is licensed under the Apache License 2.0 ([LICENSE](LICENSE), [NOTICE](NOTICE)).
  Contributions are accepted under the same license ("inbound = outbound", Apache-2.0 section 5).
  There is no CLA.
- **Sign-off (DCO).** Sign off every commit (`git commit -s`), certifying the
  [Developer Certificate of Origin 1.1](https://developercertificate.org/).
- **AI assistance.** COARIA has been developed with AI assistance (Claude Code); commits carry
  `Co-Authored-By` trailers.

## Contents

<!-- toc:start -->
- [Development environment](#development-environment)
- [Tests and lint](#tests-and-lint)
- [Branches and commits](#branches-and-commits)
- [Design decisions](#design-decisions)
- [Rules (design principles)](#rules-design-principles)
- [License notices](#license-notices)
- [Documentation](#documentation)
  - [Documentation site](#documentation-site)
- [Security and code of conduct](#security-and-code-of-conduct)
<!-- toc:end -->

## Development environment

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
uv pip install --python .venv/bin/python -e '.[dev,sim]'
source .venv/bin/activate   # the commands below assume the venv is active
export PYTHONPATH=src
```

- If you only work on the core, `python -m pip install -e '.[dev]'` is enough (Python 3.11 or
  later).
- The environment for the tests that use neither a GPU nor Genesis is
  `python -m pip install -e '.[dev,test]'`.
- The `sim` and `test` extras need Python 3.12 or later (required by numpy 2.5.5 and
  genesis-world 1.5.0).
- Details are in [docs/manual.md](docs/manual.md) §2. Docker is in §2.5; ROS 2 is in
  [docs/ros2.md](docs/ros2.md).
- For the overall design see [docs/architecture.md](docs/architecture.md); for what is computed see
  [docs/algorithms.md](docs/algorithms.md); to add machines, materials, policies and so on see
  [docs/extending/README.md](docs/extending/README.md).

## Tests and lint

```bash
python -m pytest -q
ruff check src tests scripts
```

- Run the tests and `ruff` before you push.
- What the tests check, the environments they need and the ROS 2 tests in Docker are described in
  [docs/testing.md](docs/testing.md).
- The full test suite runs in the `[sim]` environment (GPU and Genesis).
- Where numpy, trimesh, PyYAML, Genesis or ROS 2 is missing, the tests that use it are skipped
  automatically. Even in an environment with only `[dev]`, every test module can be collected.
- The CI ([.github/workflows/ci.yml](.github/workflows/ci.yml)) runs only on pushes to main
  (including merged pull requests) and on pull requests into main. It does not use a GPU, Genesis
  or ROS 2. It has three jobs: `lint` (ruff), `core` (`[dev]` only; the core tests that run on the
  standard library alone) and `test` (`[dev,test]`). The Genesis, GPU rendering and ROS 2 bridge
  tests do not run in the CI. Run them locally or in the Docker images.
- In a shell that has `source`d a ROS 2 environment, the pytest plugins on ROS's `PYTHONPATH` are
  loaded and collection can stop. `env -u PYTHONPATH PYTHONPATH=src python -m pytest -q`
  avoids this.
- Tests that relate to machine descriptions you do not have (the ones not tracked under
  `assets/`) are skipped automatically.
- The line length is 100 characters (`[tool.ruff]` in `pyproject.toml`).
- Measure performance before you write about it. Do not report unmeasured values or tests that
  were not run as results.

## Branches and commits

- Fork, create a `feature/<topic>` branch from `main`, and open a pull request into `main`
  (example: `feature/machine-command-contract`).
- Write commit messages in English. The first line says briefly what was done (example:
  `Wheel suspension`).
- Keep one logical change per commit. Update the tests and the documentation in the same commit.
- Sign off every commit (`Signed-off-by:`).
- In the pull request, write what you did, the commands you ran and their results, and what you
  have not checked ([PULL_REQUEST_TEMPLATE](.github/PULL_REQUEST_TEMPLATE.md)).

## Design decisions

- Design decisions are described, as the current state, in the documents under `docs/`. To
  propose a change to them, open an issue first.
- Contract changes also update [docs/interface_contract.md](docs/interface_contract.md) and raise
  the version.

## Rules (design principles)

1. **Keep the core independent.** `src/coaria/core`, `machines`, `terrain` and `policies` do not
   import Genesis, ROS 2, torch or LeRobot. Backends and policies stay replaceable independently.
   Real machines are never asked for the SimulationBackend `step` / `reset`. `coaria.core.machine`
   and the drive models are checked by a test (`tests/test_machine_contract.py`); the other
   modules are checked in review.
2. **Use the same contract.** The direct tensor path, ROS 2 and LeRobot use the same
   Action / Observation (command / observation) contract. The meaning, sign, normalization, rate,
   sensors and time of commands are provisional until they are agreed with the real-machine
   integrator. To change them, update [docs/interface_contract.md](docs/interface_contract.md) and
   raise the version.
3. **ROS 2 is an external adapter.** The physics loop never waits for publish, spin or image
   conversion. Training prefers the direct path without ROS. GPU-to-CPU synchronization and copies
   are measured; do not assume zero copy.
4. **Carry time and order.** Commands and observations carry clock domain, epoch, sequence and
   expiry. Realtime mode keeps the newest data in bounded queues; lockstep and training recording
   wait explicitly so that no data is lost. Buffer lifetime, ownership and CUDA events are made
   explicit.
5. **Terrain starts from T0.** The height field, volume ledger (bulk volume) and simple reaction force (T0) come
   first. Local particles (T1) and local MPM (T2) are decided by need and speed. No whole-pile MPM
   by default and no scene rebuild every frame.
6. **No ground truth in policy inputs.** Quantities a real machine cannot measure (exact soil
   volume, true terrain, true pose and so on) do not go into the observations for policies. Keep
   them separately for evaluation. Sensor stamps are acquisition times.
7. **Use the SIM ROS domain.** The bridges and nodes start only in the simulation ROS domain
   (`ROS_DOMAIN_ID` 42 by default, discovery range `LOCALHOST`).
8. **Measure before you write.** Do not state unverified APIs, unmeasured performance or tests
   that were not run as facts.
9. **Check the rights to assets.** Do not commit CAD data, meshes, textures, images, site data or
   rosbags that you cannot redistribute under Apache-2.0. Local-only machine descriptions, which
   are not tracked under `assets/` ([assets/README.md](assets/README.md)), are neither committed
   nor published. Treat images and videos that show them the same way.
10. **No secrets.** Do not commit `.env` files, keys, personal absolute paths or personal contact
    details.

## License notices

- New files are Apache-2.0 too. [REUSE.toml](REUSE.toml) covers the whole repository, so there is
  no need to add headers to existing files.
- You may put the following SPDX header in new source files (`//` for C++). Write your own name
  as the copyright holder.

  ```
  # SPDX-FileCopyrightText: 2026 <your name>
  # SPDX-License-Identifier: Apache-2.0
  ```

- When you bring in third-party code or assets, check their origin and license and state them in
  the pull request.

## Documentation

- User-facing documents exist in English (`foo.md`) and Japanese (`foo.ja.md`). Change both in
  the same pull request.
- `tests/test_docs_pairing.py` checks that each pair exists, that both have the same headings,
  and that relative links in tracked `.md` files point to tracked files.
- Every document has a table of contents (`## Contents`, generated between `<!-- toc:start -->` and
  `<!-- toc:end -->`). After you add or change headings, run `scripts/update_doc_toc.py`;
  `tests/test_docs_toc.py` fails when a table of contents is out of date. Do not edit it by hand.
- Write in short, plain sentences, consistent with the existing [docs/manual.md](docs/manual.md).
- Code comments and docstrings are written in English.
- The list of documents is [docs/README.md](docs/README.md). When you add a document, update the
  list too.
- The documents describe the current state only. The maintainer's work log is kept locally,
  outside the repository.

### Documentation site

The documents are also published as a website built with Sphinx (GitHub Pages), one site per
language (`/en/`, `/ja/`).

```bash
pip install -e '.[docs]'
python scripts/build_docs_site.py                    # both languages, into build/docs_site/html
python -m http.server -d build/docs_site/html        # open http://localhost:8000/
python scripts/build_docs_site.py --serve --lang ja  # live preview while you edit (one language)
```

- The `.md` files are not changed. The script copies them into `build/docs_site/stage/` and adapts
  the links there (links to the other language go to that language's site; links to sources and
  other files that are not on the site go to GitHub). The in-page table of contents is dropped,
  because the sidebar shows it.
- The sidebar follows the headings and the order of the tables in [docs/README.md](docs/README.md).
  Documents that are not in a table go under "Project" at the end.
- Sphinx runs with `-W`: any warning fails the build (a broken link or heading link, a heading
  level that skips one such as `##` followed by `####`).
- In a mermaid label, put half-width `( )` inside quotes, as in `A["label (x)"]`. Without quotes
  the diagram shows an error, on the site and on GitHub.
- [.github/workflows/docs.yml](.github/workflows/docs.yml) builds the site on pull requests into
  main and builds and publishes it on pushes to main. Set Settings → Pages → Source to
  "GitHub Actions" in the repository.

## Security and code of conduct

- Report vulnerabilities as described in [SECURITY.md](SECURITY.md), not in a public issue.
- The code of conduct is [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md) (Contributor Covenant 2.1).
