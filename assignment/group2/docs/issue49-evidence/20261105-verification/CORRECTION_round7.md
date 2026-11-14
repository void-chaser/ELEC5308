# Correction of the round-7 report (raw data untouched)

This note corrects the interpretation of the exploration run in
docs/issue49-evidence/20261105-road-only-endpoint. It does not edit, regenerate or delete any
raw record. The old files keep their hashes:

| file | SHA-256 |
| --- | --- |
| run_baseline.txt | 51EBE3B9DB1FE84151D234B11D437207DF0929097C66FA092FFA1210078C3725 |
| summary.txt | 94AADE1FBBFF711CEF9DE746ADCBAA2EEE64DC584B4D53A39C7973ACB4812D8D |
| frames.jsonl | 1443F70F8CEEEFDDDE7CB7185591CEA9B5D8B7E5B16E353546EDA1063435847E |
| run_manifest.json | B44935BAF1EFFBCED5B3B489A109A8444B927E73EBE2FE0903B5A94F2AE672C1 |

## 1. Why the round-7 controller hash does not match the final commit

run_baseline.txt was captured at 2026-11-05T04:21:34 with HEAD at c4f9860 and with uncommitted
round-7 changes in the working tree. Its controller hash was
C7F46E8EED7F5B5BE7AB2A938C4569E9DEB4F0E92C3D2D73CF73E01BA733EA4F.

The later commits changed the controller again:

| revision | controller SHA-256 (LF bytes) |
| --- | --- |
| c4f9860 | ABE5C5E94324E87555ED7386D1475744D91D3826C1AD48FE83112F236C27557C |
| b83081a | 6A183B11459A0F344A41756F5E5CDF1F02706F40B8F613484DFFE02CE85AB0C6 |
| e538bef | 6A183B11459A0F344A41756F5E5CDF1F02706F40B8F613484DFFE02CE85AB0C6 |

The exact run-time text cannot be recovered:

* no unreachable git blob has that SHA-256 (all 1945 unreachable blobs were checked);
* no stash, reflog entry or dangling commit contains it;
* simple one-byte deletion and newline-replacement variants of the committed file do not
  reproduce it.

Before this round's runs, a surviving controller bytecode file from the second round-7
controller process was inspected: its header recorded source mtime 2026-11-05 04:23:06 and source
size 122479 bytes (the committed source is 122480 bytes), its 33 function code objects matched the
committed controller in bytecode, names and constants, and it had no extra or missing functions.
That observation shows the difference was outside executable code at that moment. The bytecode
file was then overwritten by this round's runs, so it is not preserved and the observation is not
a reproducible artifact. No source diff can be listed.

The old hash is therefore left unchanged and the round-7 provenance gap stands. Round 7 remains
valid exploration evidence for the stop formula and the measured end position; it is not a clean
provenance run. The round-8 runs use a committed candidate, a clean tracked tree and a pre-run
record that stores every file hash.

## 2. Boundary entry versus actual braking

The round-7 summary mixed two different events. They are separated here.

* Boundary first lowers the target below the 5.0 m/s ceiling:
  t = 19.58 s, y = -213.488 m, front_remaining = 11.8104 m, throttle = 0.0367, brake = 0.0,
  final_target = 4.9937 m/s, reason = test_end_curve.
* First actual braking after cruise:
  t = 19.64 s, y = -213.193 m, brake = 0.0024, front_remaining = 11.5153 m.

The first event is the boundary acting on the target. It is not a brake command.

## 3. Corrected 5.0 m/s crossing

With a = 1.5 m/s^2, tau = 0.3 s, M = 2.0 m and a 5.0 m/s ceiling, the front distance at which
the cap first falls below 5.0 m/s is

    D_front = M + v*tau + v^2/(2a) = 2.0 + 1.5 + 8.333333 = 11.833333 m

The 4.92 m/s crossing is 11.5448 m. The vehicle cannot be at 5.0 m/s at 11.5448 m by
construction, so 11.5448 m is not a valid 5.0 m/s entry threshold.

The old summary claimed "11.8104 <= 11.55, PASS". That inequality is false and the verdict as
written is withdrawn. Under the corrected criterion (11.833333 m, with 0.05 m of one-control-
period sampling allowance at 4.92 m/s), the same 11.8104 m record passes: it is 0.0229 m below
the analytic crossing, inside one 0.0492 m sample. The round-8 analyzer uses the corrected
crossing and has a regression test that fails the same record when 11.5448 m is used.

## 4. Corrected parking summary

* Target first reaches zero at t = 23.26 s, y = -203.677 m, front_remaining = 1.9993 m,
  speed = 0.234 m/s, brake = 0.1169. The error against the declared 2.0 m margin is 0.0007 m.
* Rest at t = 42.80 s, y = -203.624 m, front_remaining = 1.9468 m, speed = 0.0.
* The 0.0530 m difference is low-speed creep after the target reached zero under proportional
  braking. It is not a second FRONT_EXTENT_M deduction.
* The 1.90 m rest-clearance bound is a subsequent confirmation criterion formed from this
  exploration measurement. It was not pre-registered in the previous round. It does not mean the
  vehicle always keeps at least 2.0 m: the declared margin is 2.0 m at the target-zero cycle, and
  the rest point is lower by the creep.

## 5. What still stands

The round-7 measurements of cruise speed (4.915-4.920 m/s), the double-deduction fix (target zero
at 1.9993 m instead of about 5.68 m), the rest position and the 1898-record hold are unchanged.
The old raw data is still the evidence for the repair effect and for choosing the 1.90 m
confirmation bound. It is not re-used as a round-8 pass.
