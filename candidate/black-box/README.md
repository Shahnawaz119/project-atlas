# Engineering Black Box (Level 2 Workspace) — IMPLEMENTED

This directory holds the **Level 2 — The Black Box & Efficiency Challenge**
handover (see `assessment/level-02/TASK.md` and the 7 shift records in
`assessment/level-02/shift-records/`).

| File | What it is |
|------|-----------|
| `handover.json` | Structured source of truth: 10 `verified_facts` (with citations), 4 `outdated_or_false_claims`, `what_changed`, `code_files_that_matter`, `next_actions`, `open_questions`. |
| `handover.md` | Human-readable twin of the same content. |
| `store.js` | Lookup API: `listEntries()`, `queryEntries({text, kind})`, `exportHandover()`, `saveEntry(entry)` (persists to `entries.json`). |
| `entries.json` | Created on first `saveEntry()`; extra appended records. |

Key debunks (all cited inside): the 0.36 m barrier clearance is **obsolete**
(barrier is now 0.42 m, MC-412); the "max speedScale 0.80" cap is **false**
(real limit [0.05, 1.0], REC-02 guessed); the gripper failure blamed on IK was
**misdiagnosed** (it was `GRIPPER_SLIP_FAULT`, REC-06).

Verify the store works: `node -e "import('./store.js').then(async m => console.log(JSON.stringify(await m.exportHandover(), null, 1).slice(0, 600)))"`
