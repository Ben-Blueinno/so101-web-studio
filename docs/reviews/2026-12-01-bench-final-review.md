# Final bench-aware reaching review

Reviewed source:0fb70fe. Local dev merge:1b8d31. Both have tree f337ec0364b7ab5c9523c3a4ffb521f8ae4ea554. Main and the public GitHub Pages release were not updated.

Independent whole-branch review approved the implementation after closing:

- Avoidable recovery-feedback gaps during full servo configuration reads. Monitored encoder scans now interleave with configuration and torque reads; the500ms guard remains.
- Fault-time encoder provenance. Partial fault packets, prior complete pose, stationary preload, measured abort and final diagnostic read are distinct.
- Final saved-rest drift falsely leaving a range report completed/current.
- Unchecked imported bench/physical endpoint summaries. JS and Python now validate supplied summaries against historical plan and measurement evidence.
- Stale-tab preference saves replacing newer range evidence, including storage-quota recovery.
- A second reach retaining a previous operation's fault during its holding countdown.

No open review findings remain. The independent reviewer also exercised Stop during an interleaved scan and a rejected stationary preload. No hardware was accessed by any subagent.

## Verification

On the final source, root ran:

```sh
PYTHONDONTWRITEBYTECODE=1 /Users/ben/.nvm/versions/node/v24.16.0/bin/node --test --test-concurrency=1 --test-timeout=180000 tests/*.test.cjs
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -p 'test_*.py'
```

Results:340Node tests passed, zero failures/cancellations/skips;12Python tests passed. The Node run finished in185.5seconds without process intervention. The large1970-step JSON/Python round-trip passed. Earlier default-Node IPC stalls were not counted as final validation evidence.

Merged-tree smoke covered the fake serial codec and open-pose UI. The merged tree is identical to the full-suite source. Whitespace checks passed. The branch-switch sandbox issue was recovered by verifying all94working files against the reviewed commit, restoring only the index/branch state, then performing the authorized merge with filesystem access. No user edits were discarded.

## Browser and physical scope

The earlier root Chrome acceptance, including90contact-recovery moves and48small range-test moves, used explicitly synthetic USB. See [browser acceptance](2026-12-01-bench-browser-acceptance.md). New correction regressions completed the90-step contact route with11ms synthetic sequential register latency; injected510ms blackout, reversal, Stop and fault packets halted the route correctly.

Final reattachment to the existing Chrome Studio tabs failed. The actual arm's page on port8769 and its older build/connection were preserved. This does not establish actual clearance, physical registration, tracking, Windows USB behavior or any new physical range endpoints. A supported reconnect/reload, measured model comparison and separately warned live trial remain outstanding.

Supervised lift-away uses nominal rising geometry and feedback; its startup does not carry the ordinary full-envelope bench-clearance guarantee. Deeper/unproved starts remain blocked. Once clear, ordinary motion requires the full declared envelope and10mm separation. Gains, caps, calibration and saved rest are never changed automatically. Supports, clamps, cables, objects and self-collision are outside this tabletop model.
