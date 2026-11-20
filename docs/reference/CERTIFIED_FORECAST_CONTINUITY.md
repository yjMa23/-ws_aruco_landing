# Certified forecast continuity: consumer-only design proposal

Status: **preimplementation consumer theory, backed by finite original-API checks; no new Source, Window, landing or timing qualification**.
Source.a, its numerical producer, Source reader, actual observations/rows, old evidence and the
ongoing Source qualification remain unchanged. Finite probes below may call only existing
validation/guard/mean-query APIs; no LP/NLP solve, Window evaluate, plant or mission is allowed.

## Problem and scope

The saved fixed availability calendar has two unavailable samples per31 ticks, at most29
consecutive available ticks. The current caller clears active_source_receipt on every H0,
although the last independently certified source proves a future absolute interval. A required
h>=.5 plus full1s tail spans at least30 availability ticks under current per-tick-fresh policy.
This is an existing protocol blocker, not a proof that the physical scene or every candidate
is impossible. The separate original command creation-gap bound is not changed here.

The proposed change is narrow: after **two genuinely different Source publications** have
confirmed the opportunity and the first terminal control has actually been adopted, COMMIT pins the certificate of that second confirmation for the entire original locked Tc.
It consumes this unchanged certificate, on fresh and unavailable ticks alike, only within its
original absolute interval. This pin starts only after the actual first ADOPT succeeds.
Before first terminal ADOPT, retain fresh-source entry/confirmation and original Proposed H0
behavior. This does not make visual_fresh true, advance a Proposed reference on an absent image,
or make an old observation a new measurement. Actual current UAV COM/state/previous/IMU still
come from the original current estimator/odometry path. No deck GT or future simulator value
is introduced. The source domain remains explicit offline bounded exact-odometry, not flight.

## Certificate and absolute time

Let a fully verified immutable receipt C have observation time t_obs, origin O, original first
publish/receive times P/R, source sequence s, epoch e, proof/artifact hashes, continuous6-axis
mean,201 actual forecast nodes and closed continuous cells. Let

    H = min(all four certified channel horizons, last actual node tau, receipt coverage end),
    I_C = [O, O+H],  0 < H <= 1.

Current receipts have t_obs=O. Their original proof already establishes the reported joint
position/velocity/orientation/angular-velocity errors for all admissible original physical
curves and every required cell/time in I_C. Missing a later observation does not negate this
already proved prediction interval. It supplies no new evidence and does not extend I_C.

For a consumer with actual current time t, state x(t), actual previous u_prev(t), and required
absolute interval [a,b] plus original total timing uncertainty delta, require

    a >= t,   a-delta >= O,   b+delta <= O+H.

All comparisons use the existing outward interval/guard semantics; no positive tolerance may
extend H. At a selected existing dense node j, t_j=O+tau_j; use its original mean/q/four balls.
For a continuous query, evaluate the original mean at tau=t_query-O. Do not rebase C2, regenerate
qhat, shrink errors, fabricate nodes after O+H, or claim a new H1 starting at t.

A derived **consumer transport profile**, not a new Source certificate, can set the immutable
packet's limits once at first certified delivery to

    maximum_transport_age = H,
    maximum_observation_age = O+H-t_obs (currently H).

These values are valid only together with the independently verified original interval and
every actual consumption interval check above. They are not a tunable positive-age constant.
The old receipt and original observation/origin/sequence/hash/first delivery remain unchanged;
the derived packet/profile has its own exact identity bound to C and named continuity policy.
The original zero-age default must remain for legacy callers. Merely changing age fields with
the existing zero-age validator is rejected. Repeated H0 frames do not call release(), change
receive_time, renew expiry, or increase the limits. A strict first delivery after O+H is unusable.
Actual strict wall time, execution-state balls and50ms still apply independently.

## What existing code actually permits

1. ContactPredictionGuard::ingest for OfflineObservedBounded allows nonnegative age limits and
   an exact offline validator; its hard age and full uncertain interval checks already enforce
   the original absolute coverage. The age0 identity requirement at guard lines249ff is for
   registered statistical/simulation contracts, not the bounded branch.
2. Guard::prepare can reuse one admitted unchanged packet at later monotone request times,
   selecting its actual old dense index. Re-ingesting the same sequence instead is rejected.
   Candidate already detects packet_same and reuses its admitted source without new ingest.
3. Current packet_from_receipt sets age limits0; ReceiptLoader's validator covers those exact
   fields. A positive-age profile therefore requires a narrow explicit consumer authorization
   and matching exact identity. It cannot be slipped past the old validator.
4. Current forecast(frame,receipt,...) binds the old frame/receipt and sets now/request_time
   from old receive_time. It needs a separate explicit current-evaluation argument; old frame
   identity must not be substituted for the current UAV measurement frame.
5. TerminalSyntheticDeckTrajectory::validate requires the observed full21 nodes/H1 grid and
   evaluation_time==source_time. It can remain unchanged if the complete old grid is retained.
6. Solver active_horizon_steps accepts initial_node_index only0/1. validate_request additionally
   restricts a nonzero offset to a .05 source age. Thus an intact old grid can represent only
   the first later tick using index1; the second absent tick/index2 is currently impossible.
7. generate_contact_opportunities explicitly requires offset0. The fixed COMMIT branch already
   evaluates only its locked T, so it need not invent a renewed20-opportunity grid on an H0.
8. Observed ContinuousForecast already evaluates absolute times within old I_C and rechecks
   its exact validator identity. Its constructor currently expects the zero-age packet copy,
   which must recognize the explicit continuity profile without weakening the Source proof.

## Smallest proposed terminal consumer change

Recommended: **retain all original21 coarse and201 dense nodes, and select a certified absolute
start index m**. At a verified current model-grid time t and original suffix index m, set

    request.initial_node_index = m,   initial.point_index = 10*m,
    request.request_time = initial.now = initial.anchor = actual current t,
    x0 = actual current x(t),  previous = actual current cache,
    active N = (T-t)/.05,  N>=1,  m+N<=20.

Keep trajectory epoch_origin/source_time/evaluation_time at O and every original node/time.
Only the rollout point list starts at dense10*m; all selected coarse nodes and dense points
must map to the unchanged indices of C under the verified logical-grid rule below. Every new private witness still undergoes original guard/tube,39/42,
5mm, numerical1e-9, full rollout, actual previous, owner and deadline gates. Source sequence
can stay s; request sequence remains the original independently increasing request identity.
History reuse may decline because m changed; no warm-start or solver result is assumed valid.

The necessary shared-consumer validation delta is restricted to the already authenticated
OfflineObservedBounded contract: permit integer m with a valid nonempty suffix, replacing the
special .05 check with exact selected-node/absolute coverage. It must not broaden synthetic,
statistical, runtime, or delayed-history contracts. Existing optional delayed offset1 reservation
flags remain offset1-only. No Source library or reader change is needed for this design.

After first actual terminal ADOPT, COMMIT supplies only the original locked T if covered and
future. Keep the original source offer indices and log the remaining mask; do not renumber old
points or claim20 new future opportunities. Before COMMIT/fresh-entry search, leave the current
20-offer policy unchanged. The original generic generator need not be generalized for COMMIT;
a narrow existing-locked-target path can avoid changing an unrelated search API.

Rejected alternatives:

- Only keeping lastReceipt or only increasing age fails original index0/1/trajectory checks.
- Rebasing origin/receive/source sequence would forge fresh identity and extend old H1.
- Padding a new21-node current H1 would invent future data beyond C; disallowed.
- A variable-size shifted trajectory is mathematically possible but changes the fixed-grid
  validator, source/evaluation semantics and solver shape more than retaining old full21.
- Recomputing Source/LP or constructing a generic asynchronous cache scheduler is unnecessary
  for these two unavailable frames and is outside the proposed minimal change.

## Original owner source-clock continuity and certificate pin

The original ownership gate independently requires nondecreasing command source_time and
`new_source_time-old_source_time <= .12`, as well as the unchanged creation gap `.10`.
Window command.source_time is the private witness packet's original O. With the fixed two-drop
calendar, replacing cached source tick562 O=1028.1 by fresh tick565 O=1028.25 yields a binary64
source jump about .15000000000009; it fails the original `.12` gate even if creation advances
only .05. Increasing an age budget alone therefore does not give a usable closed loop.

The minimal solution preserves that gate: after the first actual ADOPT, pin exactly the second
fresh-confirmation certificate until the already locked Tc. Every subsequent terminal command
has the same source O, a newly increasing original request identity, current actual x0/previous,
and a newly validated private witness. Its source jump is zero; creation time still advances
on the original model clock and is independently checked. No repeated first confirmation is
fabricated. First and second confirmations remain genuinely distinct successful Source proofs.
Original recovery/abort/reset clears the pin; POSITION ACK clears terminal qualification before
postcapture may select a newer proof. This is not permission to reuse an old command or witness.

ReceiptLoader currently replaces its validator state whenever a newer publication is verified.
The terminal pin must retain the immutable **already verified** packet/continuous identity and
its mission/guard/axis-generation binding; it cannot keep a callback whose meaning silently
changes when latest-publication state is overwritten. New proofs are still all verified;
any actual Source failure, recapture/reset or generation mismatch invalidates both eligibility
selections. There is no error-to-H0 downgrade and no Source mathematical recomputation.

## Exact model-grid identity and binary64 aliases

For this explicit offline consumer profile let the original case clock be B and dt=.05.
The independently checked source frame tick k has the actual binary64 origin
`O = fl(B + fl(dt*k))`; a later current tick n has `t = fl(B + fl(dt*n))`.
The complete unchanged packet has `tau_j = fl(j/200)`, j=0..200, and the coarse suffix
m=n-k must be an integer with j=10m and a nonempty original horizon suffix. A refined model
point uses the actual original model evaluation, with its logged tick/sub-index; the identity
must be reproduced from the original case clock, source tick, current tick and dense index.
Receipt sequence is bound to its source tick (packet sequence is original tick+1). No rounded
`(t-O)/.05` heuristic, arbitrary epsilon, substituted source timestamp or renamed sequence is
an identity proof. Wrong base, epoch, source tick or index is rejected.

Two evaluations of that same logical point can be distinct binary64 values. A real saved
receipt101 has O=1005.05, and its canonical O+.05 is one ULP below actual frame102 time1005.1.
Current Guard::prepare already accepts this mismatch and incorporates it into time_error;
current candidate and rollout exact-equality gates reject it before solving/propagation.
The consumer extension must distinguish **unchanged source anchor** from **actual execution
anchor**, verifying their common original logical-grid identity before accepting either
representation. It must not change any packet mean, actual q, error ball, source node time,
trajectory source/evaluation origin or model/current measurement time to force equality.
The execution schedule remains the actual original schedule; the original guard adds the
actual anchor mismatch to the tube time error. An equality bypass for unrelated packets or
unverified times is forbidden. Delayed-reservation contracts keep their original offset1 rules.

In addition to the exact discrete identity, require an independently reproduced outward
coverage enclosure. With the existing Source interval operations define

    E_j = I(O) + I(tau_j) - I(O),
    E_cell = I(O) + I(tau_left,tau_right) - I(O).

The exact binary64 actual-relative value F(t)-F(O), and the full required execution/clock
interval expressed relative to O, must be contained in the corresponding proved node/cell
clock envelope. The physical producer and independent physical reader already use these
outward expressions and the mean-derivative clockpad in every whole cell. The consumer uses
those already proved envelopes; it does not create a new error proof or shrink a ball. Where
an endpoint has an adjacent cell, the original adjacent-cell maximum remains unchanged.
Any claimed alias not covered by the old proof is rejected rather than accepted by closeness.

Separately, the **full uncertain absolute consumption interval must still lie in old [O,O+H]**.
The outward clock enclosure is not permission to extend H. The finite 600-source-tick by
201-dense-point sweep gives120600 exact Fraction memberships,35766 distinct aliases and maximum
alias2.2737367544323206e-13s. Four j=200 global-clock representations (source ticks463/468/473/478)
are strictly beyond oldH=1 and must be rejected, even though they lie inside E_j. This finite
case-grid check is evidence for the specified original clock only, not a universal time lemma.
Future tests must reject wrong logical indices, an unenclosed alias and every old-H overflow.

## Postcapture exact requirements

Current postcapture_command requires packet.prediction_valid and active_source_receipt. It
selects dense point4 at first Tc+.020 ACK (origin forcedTc) and point0 afterward. With old C,
select the actual old dense index j satisfying the verified original grid identity,
often10*m+4 for the ACK and10*m for grid ticks. Preserve original q/balls and log that original index. Current bind_feedback
must stop demanding origin==Tc/point4 when the explicit used-source proof supplies the proper
absolute point (including only the verified logical-grid alias rule below); the ACK's actual time/hold .020/.030 and the full1s tail remain unchanged.

ContinuousForecast::at already rejects outside I_C. The normal controller/plan also reads the
fixed planning endpoint **Tc+.900**, not just current time and time+hold. Require coverage of
all actual planning queries and the commanded interval: at least time, time+hold, Tc+.900 for
a new initial plan, plus every plan/tail query. An old source whose present point is covered
but Tc+.900 is not covered cannot authorize that plan. No shortened dwell is allowed.

Expiry during terminal COMMIT follows the original Window hard RECOVER path. In current code,
postcapture source loss is instead original hard fail-stop POSTCAPTURE_SOURCE_* inside an early
contact_continuation branch. This proposal preserves that fail-closed behavior; it does **not**
pretend a postcapture RECOVER bridge already exists. If actual postcapture recovery is required,
root must explicitly route it through the existing public recovery path; no new bridge/timer
is silently included here.

## Minimal retained state, invalidation and logs

Use one existing optional last qualified receipt/frame/packet, not a new cache framework.
A ready new Source must still complete the original reader and be retained as the latest
verified publication. While terminal COMMIT is active it must not replace the pinned second
certificate. After the original POSITION ACK clears terminal qualification, the separate
postcapture consumer may select the latest verified publication and reuse that latest identity
on genuine H0 inside its original domain. The latest-publication and pinned-terminal roles
are two explicit selections of existing receipt/frame values, not a generic cache framework. A failed producer, incomplete/failed proof, wrong epoch/domain, regressed clock,
recapture/axis generation reset, task/guard reset, explicit recovery/abort or expired required
coverage clears eligibility and follows original failure handling. Only genuine unavailable
frames with no Source failure/reset may retain C. Do not use a stale certificate to mask an
actual mathematical failure. ReceiptLoader should not clear its identity merely because no
new observation was available; its original verify failure must still clear it.

Emit one SOURCE_USE record for each actual consumer request, containing current tick/time,
phase, actual current state/cache reference, current frame readiness/availability, and **used**
source receipt/frame members, s/e/O/t_obs/P/R/hashes, original axis/task/guard generation, required
absolute interval and original dense/coarse indices. Keep current/fresh publication separate
from usable certified prediction. Never set warmup.visual_fresh from held C.

Independent consumer audit must look up the actual used verified receipt, not publications[tick+1].
It must reproduce the strict coverage/index mapping and current x0/previous binding; original
21 input nodes remain unchanged and active nodes are exactly that old suffix. The first two
Source confirmations still require distinct verified publication IDs and no held substitution.
Only subsequent COMMIT/continuation may reuse C. Existing private-witness, actual hold/governor,
physics, capture/first-touch/dwell and same-version strict gates remain full conjunctions.

The current entry-information audit's per-tick source/current20-offer assumptions must not be
silently fed held data. Preserve fresh A/S/I before ENTRY; for already committed use, explicitly
mark continuation and audit the selected old absolute source/index/mask instead of pretending a
current publication. That is a consumer/reader contract extension, not Source requalification.

## Acceptance and nonclaims

Finite original-API smoke has tested existing0-age stale rejection; unchanged-payload authorization;
one admitted source prepare at old indices10/20 without re-ingest; hard expiry/full-interval
rejection; reset invalidation; current index1 validation and index2 rejection; generator offset0
restriction; continuous old-interval query and Tc+.900 limitation. It must not call solve(),
Window::evaluate(), Source::step(), SourceVerifier main or a plant.

Future approved implementation needs directed original2-drop calendar tests, distinct fresh
first confirmations, same-source post-COMMIT fresh-body witnesses, all corruption/expiry/reset
negative tests, complete independent used-source audit and original all gates. The present
proposal removes a protocol barrier only; it promises no Bound, capture, physical landing,
continuous dwell, performance or strict50ms success.

## Recorded finite evidence and scope

The original9-test probe, additional actual-receipt alias/owner probe and exact-grid sweep are
under build/contact_observed_static_20261028/endpoint_recovery_20261107/
certified_forecast_continuity_20261109. They read immutable diagnostic7 receipt100/101 and real
current state/cache frames. The positive-age guard case is an explicitly conditional exact-
identity test profile, not a production receipt authorization. Original zero-age identity
rejects changing only those age fields. No LP, NLP, Source, SourceVerifier, Window evaluation,
plant or mission was called. Build/setup/fixture failures are kept separately with their actual
exit codes; only the corrected finite probe has the passing scope stated in its process record.

The proposed consumer admission changes need their own exact same-version identity and
independent audit. The original fullP, every original row, HPIPM100iterations/four1e-9, strict
POINT and original global endpoint1e-9, NMPC100iterations/four1e-8, path39/terminal42,5mm,
contact/capture/continuous1s,30s task, original sensor drops/seed and strict50ms remain unchanged.
No claim is made that any future solve or original physical/capture/dwell gate will pass.


## Actual used endpoint records and request generation

The current measurement publication and the consumed certificate are different objects during
COMMIT. OBSERVED_INPUT remains the current publication, including genuine H0. The endpoint
results of a Window invocation must enumerate the original coarse endpoints of that invocation's
actual forecast, not the current measurement's data.terminal_times_s. Otherwise H0 emits an empty
endpoint array while an actual old-certificate candidate has been solved. No new offer, node,
measurement or witness is created by correcting this log source. All statuses still come from
that invocation's actual attempts. Record generation_at_request from the actual
forecast.initial.expected_generation used by the call; retain PLAN.generation as state-after.

The original Window may reset its binder during an invocation. In particular, an empty-offer
WAIT with no submitted candidate increments generation once, and COMMIT at the original locked
Tc performs its original hard RECOVER and increments generation once before POSITION ACK.
SOURCE_USE.task_generation describes the request, not that later state. Independent auditing
must bind it to generation_at_request. State-after may differ by exactly one only for these
original reset branches: no attempts/command, exact original reason/state and empty offers;
for terminal exhaustion additionally require now==the immutable original Tc. Such a reset is
no Bound/adoption and clears the pin through the existing PLAN recovery event. Other generation
changes remain rejected. Subsequent postcapture use binds the actual POSITION ACK generation.
This corrects event provenance only; old Source contents/H, Window transitions, actor calls,
physical dynamics and all numerical/time thresholds are unchanged.


## Original endpoint wire boolean domain

The unchanged generated OBSERVED_ENDPOINT_RESULTS writer uses a fresh ostream with
setprecision(17), without boolalpha. Its `eligible` and attempted `solver` values are streamed
C++ bool values and therefore JSON integer0/1; the no-attempt solver branch instead writes the
literal JSONfalse. These two endpoint fields also occur as true/false in isolated component
fixtures. A real Bound confirmation requires each to be exactly JSONtrue or exactly integer1.
Integer0/JSONfalse is not an affirmative Bound; float1.0, other integers and strings are invalid
affirmations. This wire-domain interpretation applies only to endpoint eligible/solver in the
Source-use and handover audits. It does not convert a numerical status into a private witness.

All thirteen raw feedback flag fields remain strict JSONbooleans, as do the existing Source,
request/feedback/acceptance and authority flags. Enum/status/private-command bindings, exact
request/state-after generation, Source identity, physical gates and timing limits remain intact.
No emitter, ELF, Source, mathematical reader, solver or storage change is required. Preserve the
prior generation correction and all old reports; renew the Python component/whole-suite checks
and independent review before replacing final admission pointers.
