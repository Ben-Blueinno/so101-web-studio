# Setup interface audit and simplification

Scope: local `dev`, based on `0f24315`. The five accepted setup stages, USB protocol, calibration capture, motion verification, safety tolerances and stored documents are retained. No real hardware was used for this interface change.

## Findings

1. **Readiness copy overclaimed current motor health.** Calibrate used a cached connected state to say all six motors had passed connection checks, even after a subsequent read failed. Step help now describes the available calibration; Connect and Test describe the actual prerequisite rather than offering instructions for hidden controls.
2. **An optional task dominated calibration.** The full tabletop mapper, four capture/retake pairs, three confirmations and long instructions were visible on every connected calibration screen. It is now a closed optional disclosure with an honest summary. Opening it activates the preview. Closing it, changing stages or changing arms stops that preview.
3. **Saved evidence and a new draft looked alike.** Reconnect review now shows its confirmation and review action. A new map has one next missing contact to capture, retains retakes for captured draft contacts, and shows save only when the draft forms a plane. New map and Cancel keep the previous saved estimate intact. Error summaries show Needs attention when the disclosure is collapsed.
4. **Setup repeated controls and navigation.** Disabled restore controls no longer compete with the connected calibration action. Supported disconnect recovery lives inside the new-calibration disclosure. The five stages remain on one compact row; two-arm context uses explicit Right · A and Left · B buttons with separate retained states.
5. **Program tools consumed space outside their task.** Codebook now opens from the preview toolbar instead of its own mostly empty workspace row. Desktop keeps the existing split layout. Narrow screens show a dedicated Codebook view; Close restores the editor and focus. The unrelated top-level destinations have less visual weight.
6. **Recalibration could leave an older export draft.** A separate configuration change adds a reviewed Use USB settings as draft action. It does not write hardware and does not persist until Save. The old tabletop export validation remains in place.

## Decisions and limits

- Primary actions keep text. Utility icons keep accessible names and hints.
- Support/torque instructions and the preview-only limitation remain visible inside the mapper. Contact spacing, fixed jaw opening and the marked point are stated beside capture controls; detailed explanation is expandable.
- A saved map's fourth-point residual is diagnostic evidence, not a physical-clearance pass. This pass does not change the bench guard or resolve uncertain real model registration.
- Existing help was updated for the optional mapper, per-arm buttons, mobile Codebook and reviewed USB draft replacement.

## Verification

The focused controller suite passed 140 tests after integration review. The expanded UI and student-first-use command then passed **190/190**:

```sh
node --test tests/studio-*.test.cjs tests/setup-workflow.test.cjs tests/student-first-use.test.cjs
```

It covers per-arm stage retention and locks, optional-preview visibility, saved-map review, new-draft/cancel/reconnect transitions, capture errors, retakes, Stop routing, calibration state actions, USB draft review and torque release. The first new behavioral tests were observed failing before implementation. All versioned assets in `index.html` now share `2026.12.05-first-use-setup-ux-r1`; the existing compiler/worker query inheritance is retained, and the cache-coherence regression passes.

## Rendered acceptance and limits

The parent reviewed the actual simulated-USB Calibrate and Program screens and their hierarchy. The independent browser reviewer reported these checks on the integrated implementation:

- At 320 px width, all five setup stages remain visible and the document has no horizontal overflow.
- Mobile Codebook opens as its own reference view; Close restores the editor and focus.
- Capture and retake keep keyboard focus on the next visible control. Cancel restores the saved-map summary.
- Two-arm simulation completed two grouped wrist movements. The arm selection and labels remained available in their intended contexts.
- Files works by keyboard. Stop remains visible and usable on mobile with an error notification present.
- Cancelling and confirming Use USB settings as draft produced no hardware writes in the simulated adapter.

The browser run did not verify real saved-map replacement/review, themes or reduced-motion rendering. It was not a full screen-reader audit. Physical torque, tracking, stopping, contact alignment and tabletop clearance are not verified by these UI tests; the connected real-arm page was left untouched.
