# Log32 review and calibration changes

Source `/Users/iansiple/Downloads/shot_detail (32).csv`, session20261207_210723_720_Pickles2026Teleop_19d640bf.125.137s,18requests/18feeds/18normal timer ends; user18observations match in order. Zero dropped rows.

## Applied changes

- SINGLE_BALL_RPM_BONUS125->75, per user subtract50. Normal feed0.4/0.4/0.3, one-ball feeder0.6 retained. TuningOFF.
- Approved+33RPM forvolleys4/18 uses actual-field position corrections fading to zero within2in, not globaldistance-row edits.4 and5 nominal distances45.022/44.994in are nearly identical but positions8.68in apart: raising the shared distance row would also raise the one-ball shot the user wanted lower. Global distance rows remain unchanged.
- Approved-2finalfieldX at12/14/16 uses physical X/Y,2in radius, after the existing picture/region rules. No automatic mirroring. Exactcenter values below.
- Fresh diagram F1/F2/F3 mark local aim adjustments; P1/P2 mark localRPM adjustments. Values shown are actual combined map calculations.

| Volley | Result/observation | X,Y | Heading | RequestedRPM | Max sampled aim error |
|---:|---|---|---:|---:|---:|
| 1 | 3/4; first short | 11.314, 9.227 | -176.0 | 3272.1 | 4.52° |
| 2 | 4/4 good | 78.744, 10.873 | -83.5 | 3001.1 | 1.40° |
| 3 | 4/4; last low | 38.671, 127.634 | 70.0 | 2993.3 | 4.89° |
| 4 | 3/4; first short; approved+33RPM | 60.466, 129.020 | 142.0 | 2981.0 | 4.87° |
| 5 | 0/1 high; reduce one-ball bonus50 | 69.089, 128.067 | 119.3 | 3106.0 | 5.05° |
| 6 | 3/4; last high | 93.910, 11.698 | -118.6 | 3129.0 | 1.65° |
| 7 | 3/4; first low/fourth high | 35.951, 11.596 | -32.8 | 3043.6 | 4.15° |
| 8 | 2/3; second high; asks about outtake | 32.411, 13.746 | -51.1 | 3042.0 | 4.35° |
| 9 | 4/5; fourth low | 88.760, 129.157 | 78.5 | 3012.6 | 1.35° |
| 10 | 1/1 good | 68.003, 131.162 | 165.7 | 2990.1 | 5.27° |
| 11 | 0/2 while moving; exclude calibration | 68.283, 131.096 | 165.9 | 2987.7 | 10.80° |
| 12 | 2/2; -2finalX | 61.825, 133.293 | 166.8 | 3019.5 | 4.61° |
| 13 | 1/1 good | 61.488, 131.080 | 167.6 | 3106.0 | 10.39° |
| 14 | 4/4; -2finalX | 59.560, 10.971 | -94.6 | 3013.1 | 0.83° |
| 15 | Perfect; load unspecified | 33.831, 9.659 | 167.4 | 3084.5 | 3.09° |
| 16 | 5/5; -2finalX | 41.482, 127.162 | 117.0 | 2981.0 | 3.90° |
| 17 | 3/3; last path different | 38.684, 131.567 | 120.8 | 2992.3 | 1.36° |
| 18 | 2/3; second low; +33RPM | 56.352, 12.916 | -112.8 | 2981.0 | 2.91° |

## Final aim requests

| Volley | Robot X,Y | Previous target X | New target X |
|---:|---|---:|---:|
| 12 | 61.825, 133.293 | 58.591079 | 56.591079 |
| 14 | 59.560, 10.971 | 58.874485 | 56.874485 |
| 16 | 41.482, 127.162 | 61.468329 | 59.468329 |

RPMincreases at4/18:2981.039847495->3014.039847495 at their respectivecenters. No change to currentglobal+45above60in or to unaffected shared distance calibration. LocalRPMincreases compose with inventorybonus,trim and held feed target; manual tuning stillfinal/exact.

## What the log supports

No jam_reverse/outtake state appears between58s and66s, including volley8s feed.8 completes its full timedfeed normally. High ball there is not explained by a logged outtake. CachedRPM near beam cues varies roughly+48,-80,+134 relative to target; beam clear timing is upstream passage evidence, not exact wheel exit or perfect ball numbering.

At first cues1/4/7, sampledRPMerror(measured-target) isabout+68/-24/+42, whiletarget-measured turret errors are-3.2/-4.0/-3.8deg. Those first misses do not all show low startingRPM. The user-approved+33 at4 is an empiricalmap trial; it does not establish the underlyingfirst-ball cause.

Per-volleyrequestedRPM staysheld during actualfeeding. Selectednormal powers0.4/0.4/0.3 andone-ball0.6 matchcommands. Do not blame fresh pose lookup/setpoint movement for intra-volleyheightspread.3 last-cue speed~48belowtarget;6 last~44above;17 middle/last cues~-78/+93 suggest load/recoveryvariation consistent with differingpaths, but post-impactencoder speed cannot prove launched ball velocity.

Filteredfeedingvoltage averages~12.99V at1 through12.3Vat17;13raw dips10.885V despite a made singleball,5raw11.283V despite highmiss. Voltage alone is not a scoring explanation. Fasterfeedingvoltage filter0.15s already active; no additionalboost/PID change made here.

Inventory caution: attempted/launched ball numbers are not initial loaded inventory.10tracked2 butshot1,11tracked0 then shot2 only~0.19s after10ended; these may be residual/incoming balls split across timedvolleyboundaries.14tracked3 versus4launched and18tracked2 versus3launched couldinclude in-transit arrivals; do not declare specific falsecount without the physical initialload. Five-ball9/16 exceed intentionally boundedfour-position model.

11is excluded fromcalibration per operator. Its measuredturreterror rises10.8deg duringfeed;13also haslate10.4deg maximum whileturning afteroneball passage. These lateerrors do not prove the actuallaunch error, and committedfeed is intentionallynotcancelled bymotion/aim loss.

## Verification

Compile succeeded. New22map-import checks verifyfinalX changes,localRPM4/18,unchangedY, no automaticmirroring, invalidconfig errors;50one-ball/region checks verify75bonus,pinnedmanualRPM,movingcompensation andheldRPM;201shot/control,32tuning,173logging,10737visualpolicy checks remainpassing.7explorerchecks compareJava/model, now including localRPM contribution. Historical nearby calibration expectations updated only where the approvednewlocalradius applies. Additionalphysicalpractice still needed.
