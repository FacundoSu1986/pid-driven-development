---
name: pid-driven-development
description: Use when iterating toward a spec across repeated edit-test cycles — fixes aren't converging, you keep re-editing the same code, a previous fix failed, requirements shifted mid-task, or you feel the pull to rewrite or thrash instead of making small measured corrections.
---

# PID-Driven Development

## Overview

Coding agents diverge in predictable ways: they stack fix on fix without measuring (thrashing), they panic-rewrite when requirements move, they push harder in a direction that is making things worse, and they call "almost passing" done. These are not random — they are the exact failure modes of an **unregulated feedback loop**.

A PID controller is the century-old engineering answer to keeping a loop stable. This skill borrows its *discipline* — not its arithmetic — to regulate how you converge on a spec. It is a mental model, not an algorithm: you will not compute gains. You will measure the error, correct in proportion to it, and refuse to keep integrating a correction that isn't working.

**Core principle:** Every code change is ONE step of a measured feedback loop. Measure the error, apply the smallest correction that fits it, re-measure. Never correct blind, never correct twice without re-measuring.

**Violating the letter of this loop is violating the spirit of it.** "I basically know it's closer" without a fresh measurement is a violation.

## The Iron Law

```
NO CORRECTION WITHOUT A CURRENT MEASUREMENT.
If the error has not shrunk after 3 corrections, STOP —
change the loop, do not turn up the gain.
```

"Turn up the gain" = try harder / edit bigger / add another fix. Three non-converging corrections is not a hard bug you can push through. It is **integral windup**: the signal that the loop itself — your model of the problem — is wrong.

## When to Use

Use whenever you are converging on a target across more than one edit-test cycle:
- A test or spec is red and you are about to change code to make it green.
- A previous fix didn't work and you're about to try another.
- You've edited the same function two or more times.
- Requirements changed while you were mid-implementation.
- You inherited a half-finished change and are about to "engage."

**Use this ESPECIALLY when:**
- You feel the urge to rewrite something that partly works.
- You're "pretty sure" a change helped but haven't re-run anything.
- The failure count went *up* after your last edit and you want to push on.

**Don't use for:** a single mechanical edit with an obvious, one-shot outcome (rename, typo, formatting). One measured step is not a loop.

## The control loop

Run these every cycle. You may not skip a measurement.

1. **Setpoint — define the target, verifiably.** Write the acceptance criterion or a failing test *before* editing. "Works" is not a setpoint; "`test_x` passes and nothing regresses" is.
2. **Measure — read the process variable.** Run the tests / linter / build / type-checker. An objective signal, not a feeling.
3. **Error — name the exact gap.** Which assertion, which line, which unmet criterion. Vague error → you haven't measured.
4. **Proportional — size the correction to the error.** Small gap → surgical diff. Do not rewrite a module to fix one line.
5. **Integral — watch accumulated error.** Same class of failure recurring across cycles means a root cause, not a surface bug. Count your attempts.
6. **Derivative — watch the trend.** Is each cycle net-closer? If failures are *growing*, you are diverging — stop and reassess, don't accelerate.
7. **Apply ONE correction, then re-measure.** dt has advanced; the previous green is void. Go to 2.

## The PID → coding map (faithful, grounded)

| Control term | What it means in the loop | Concrete trigger / red flag |
|---|---|---|
| **Setpoint** | Verifiable target written before coding | Editing before the target is written down |
| **Process variable** | Objective measurement (tests/lint/build) | Reasoning from "it should work" |
| **Error** | The named, specific gap | "Something's off" with no failing assertion |
| **Proportional** | Correction sized to the error | Module rewrite for a one-line bug |
| **Integral** | Recurring error → root cause | Same failure class across 2+ cycles |
| **Integral WINDUP** ⚠ | Stacking corrections without converging | **3 corrections, error not shrinking** |
| **Anti-windup** | Cut the loop, question the model | Reset context; hand to `systematic-debugging` |
| **Derivative KICK** ⚠ | Panic-rewrite on a setpoint change | Requirements moved → scrapping working code |
| **Derivative (trend)** | Convergence vs divergence per cycle | Failure count rising after an edit |
| **Direction (sign)** | The correction must reduce error | Change made it *more* red → revert, don't push |
| **dt (fresh signal)** | Measurement is only valid for the current state | Trusting a green from before your last edit |
| **Steady-state offset** | Residual error after "almost" | Calling 9/10 passing "done" |
| **Auto/Manual (bumpless)** | Seed from current state before engaging | Slamming a big first change onto inherited work |

## Red Flags — STOP

If you catch yourself thinking:
- "That probably fixed it" — *without re-running.*
- "Let me also change X while I'm here" — *bundling untested corrections.*
- "One more try" — *when you've already tried 2+.*
- "The requirements changed, I'll just rewrite it" — *derivative kick.*
- "More tests fail now, but I'm on the right track" — *wrong sign.*
- "It's basically passing" — *steady-state offset left unclosed.*
- "I'll trust the earlier test result" — *stale dt.*

**All of these mean: STOP. Re-measure, or change the loop.**

## Common Rationalizations

| Excuse | Reality |
|--------|---------|
| "I know this change helped." | Then re-running costs seconds and proves it. Unmeasured = unknown. |
| "This bug is just hard, one more fix." | 3 non-converging fixes = wrong model, not a hard bug. Question it. |
| "The spec changed, cleanest to rewrite." | Rebase against current code; make the minimal delta. Kick destroys working state. |
| "More failures now, but closer conceptually." | The sign is wrong. Revert. Divergence is not progress. |
| "9 of 10 pass, close enough to move on." | Residual error is error. Drive it to zero or it compounds later. |
| "Small change, no need to measure again." | Small changes cause failures too. dt advanced; the old signal is void. |
| "Bundling fixes is faster." | You can't tell which one worked, and one may mask another. One step per measurement. |

## Handoffs

This skill regulates the *loop*; it delegates the *work* at specific points:
- **Windup (3+ non-converging corrections)** → `systematic-debugging` to find root cause instead of stacking fixes.
- **Setpoint definition / measurement** → `test-driven-development` to make the target a failing test first.
- **Steady-state offset ("almost done")** → `verification-before-completion` to drive residual error to zero.

## Worked example — catching windup

Target: `parse_iso_date()` should pass `test_parse_iso`.

1. **Setpoint:** `test_parse_iso` green, no regressions. (written down)
2. **Measure:** run it → RED, `expected date(2024,1,1), got None`.
3. **Error:** parser returns `None` on `"2024-01-01"`.
4. **Correction 1 (proportional):** add an ISO branch. Re-measure → RED, new error `ValueError: unconverted data 'Z'`.
5. **Correction 2:** strip `Z`. Re-measure → RED. **Correction 3:** tweak the format string. Re-measure → RED.
6. **Windup ⚠** — 3 corrections, error not shrinking. STOP. Hand to `systematic-debugging`: root cause is upstream — the caller passes an already-`datetime` object on the second path, so the string branch never runs. Fix at the source. Re-measure → GREEN.
7. **Steady-state check:** one timezone edge test still fails → `verification-before-completion` closes the residual.

Blind persistence would have produced correction #4, #5, #6 on the wrong layer. The loop caught it at 3.

## The reference implementation

The same principles, implemented for real machines, ship in `reference/` as a
production PID controller (Python · Node.js · Java) with anti-windup, derivative-
kick suppression, and dynamic `dt`. Read it when you want the discipline made
literal — see `reference/LIBRARY.md`.

## Real-world impact

The failure modes this skill targets are the expensive ones: an agent that
thrashes 6 fixes on the wrong layer, or rewrites a working module because a
requirement moved, burns far more time and trust than the measure-first loop.
Catching windup at correction 3 instead of 8, and refusing to bundle unmeasured
changes, is where the time is saved.
