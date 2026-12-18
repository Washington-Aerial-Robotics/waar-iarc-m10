# KiCad Team Workflow

This repo uses a project-level lock so that only one member edits a KiCad project at a time.

## Files

- `Hardware/PCB/<PROJECT>/<PROJECT>.project-lock`: the project lock. Tracked by Git LFS with the `lockable` attribute (see `.gitattributes`). Holding this lock means you are the only one allowed to change the project.
- `kicad-team.json`: shared team settings. `admins` lists the members who can force-release a lock. `main_branch` is the branch that merged work lands on.

## Rules

1. Start editing only through the KiCad Team Manager. It takes the project lock before KiCad opens the files.
2. Finish editing uploads your work to your own branch, merges it into `main` if there are no conflicts, and then releases the lock.
3. If upload or merge fails, your work is kept and the lock stays with you. The Team Manager offers a retry or recovery option.
4. While another member has unmerged changes for the project, no new editing session can start.
5. Only the admins listed in `kicad-team.json` can force-release a lock. Before a force-release, the holder's saved work is pushed to a backup branch.

Do not merge into `main` by hand. The Team Manager checks for conflicts and pending changes before merging.

The per-file locks on `.kicad_sch` and `.kicad_pcb` remain in place for now and will be retired once the project lock is in use.
