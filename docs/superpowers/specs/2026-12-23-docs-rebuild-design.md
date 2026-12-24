# Documentation rebuild

Approved by the owner on 23 December 2026.

**Why:** the docs described retired parts, wrong pins and an old robot design, and gave AI tools no instructions.

**Readers:** the owner, anyone building or reviewing the robot, and AI coding tools.

## Design

- `README.md` for status and links, `docs/` for guides, `AGENTS.md` for tools (`CLAUDE.md` imports it), short subproject READMEs.
- Pins, rails and connectors live only in `docs/hardware.md`.
- One version name: design v1 and board Rev 1.0, because nothing has been built.
- `mechanics/` is labelled as an earlier prototype design. Nothing is deleted.
- Planned, simulated and calculated items are labelled as such.
- Small fixes: MIT `LICENSE`, RViz config missing from git, quad PSRAM, outdated firmware comments.

## Approaches considered

- **Guides in `docs/` with short READMEs (chosen):** each fact has one home.
- **Correct the READMEs in place:** less work, but pin tables stay duplicated and would drift again.
- **A generated documentation site:** more tooling than the project needs now.

## Checks

- [x] Every relative link and heading anchor resolves
- [x] Pin, servo and connector tables match a netlist exported from the schematic
- [x] Diagrams render
- [x] Simulation, ROS and main firmware commands run
