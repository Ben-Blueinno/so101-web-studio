# Proposed contact-recovery amendment

Status: approved by the user on 1 December 2026 (“Implement supervised lift-away”). This explicitly replaces the original full-envelope requirement for the labelled contact-recovery startup segment only. Ordinary motion retains the original full-envelope requirement.

## Why a decision is needed

The approved design requires every route, including lift-away recovery, to include the current controller's full 5-unit movement corridor. Offline checks of the recorded poses find no permissible first edge under that contract. An ideal upward shoulder/elbow move exists, but the controller has not established a bound that excludes a brief downward/reverse excursion. A sampled stop threshold is not a guarantee that physical motion stays inside it.

The requested automatic preparation therefore needs a distinct supervised contact-recovery contract, or must remain limited to starts with sufficient clearance. Merely returning “No checked route found” is not completion of automatic reaching from the recorded contact case.

## Proposed recovery mode

Keep the ordinary planner's full motion-envelope and 10 mm clearance requirements. Add an explicitly labelled **Lift away under supervision** startup segment for a registered pose in the existing at-most-3 mm shallow-contact band. Students do not position the arm by hand.

For this startup segment, find a nominal geometric path that raises every initially offending region and creates no new nominal bench contact. Use one joint at a time, at most 1 degree or 1 gripper percentage point per command. Smaller commands do not imply a guaranteed physical speed or force limit. Prefer shoulder/elbow lift-away only when the actual geometry supports it; there is no fixed-joint-order fallback.

Recheck all-six raw positions and model clearance immediately before each command and on every feedback sample. Preserve the existing 0.5-unit arrival/500 ms hold criteria, inactive-joint checks, faults, raw limits, outer 5-unit path-fault monitor and Stop. Stop on measured worsening outside the declared registration/tracking uncertainty, absent progress or any tracking/fault failure. Never increase gains/caps, retry a failed step, or silently widen limits.

The startup segment is **not certified against the full 5-unit bench envelope**. Feedback may detect an excursion after it happens; encoder readings do not measure contact force. Its UI and report must say “Recovery under supervision,” never imply guaranteed contact-free physical motion. This is the material difference from the original design.

Once the arm has sufficient measured/modelled clearance for the full envelope, switch to the ordinary checked route. Use one warning and confirmation for the complete previewed startup and ordinary route. Verify physical/model registration and jaw reference without asking the operator to pose the arm manually. If that registration is inconsistent, or the starting geometry is deeper than the band, do not move.

## Acceptance

Require deterministic nominal separating-path tests for both recorded poses, independent inspection of every affected region, runtime worsening/no-progress/Stop tests, all subsequent ordinary-path checks, and explicit recovery status in the preview/report. A separately warned supervised physical trial is required to establish actual performance on this arm. Model or fake-USB tests alone are insufficient.

Alternative: retain the original strict full-envelope contract. Automatic reaching can then operate only from sufficiently clear starting poses; the recorded bench-contact case remains blocked. No claim of solving that case is permitted.
