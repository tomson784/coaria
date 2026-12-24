## Summary

<!-- What does this change, and why? Link the issue if there is one. -->

## Tests

<!-- Commands you ran and their results (which extras / backends / GPU). -->

## Checklist

- [ ] `pytest` passes (state which extras and backends) and `ruff check src tests scripts` passes
- [ ] Core stays free of Genesis / ROS 2 / torch / LeRobot imports
- [ ] No ground truth that a real machine cannot measure in policy inputs
- [ ] Docs are updated in English and Japanese (`foo.md` and `foo.ja.md`), including `docs/interface_contract.md` if a contract changed
- [ ] Performance claims are measured, with the conditions stated
- [ ] Added assets (meshes, images, data) may be redistributed under Apache-2.0
- [ ] No secrets, personal paths or contact information
- [ ] Commits are signed off (`git commit -s`, DCO)
- [ ] Bridges and nodes run only in the SIM ROS domain
