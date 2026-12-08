# Lower/upper practice review: logs34/35

Lower:20261207_225834_386_Pickles2026Teleop_d913f084,261.172seconds. Upper:20261207_230730_856_Pickles2026Teleop_e9c5332b,204.982seconds. Lower24 starts/22feeds/2prep cancellations; operator explicitly combines feed sequences11/12 into physicalvolley11. All21lower notes and19upper notes mapped. Upper19starts/19feeds.

## Applied calibration

13 physical-field finalX corrections and7 physical-position RPM corrections were added. Corrections affect only their recorded field half, fade over2in and compose with current independent upper/lower RPM curves. PositionRPM patches avoid changing good shots elsewhere at nearly the same distance. Upper2 +20,4 -50,8 +50,12 +33; lower18/19/20 +50 each. Upper13 optionalincrease leftunchanged because4/4 andno clear measured demand. User explicitly holds lower11/15 aim edits and lower12 neighborhood for orientation review. OthernoteswithoutnumericRPMincrease remain observed outcomes, not invented calibration.

Overlapping fieldaim patches now use distance-scaled inverse-square weighting plus existing radialcoverage, exactat recordedcenters and smoothbetweenthem. Oldisolatedpatches unchanged. Diagram matchesJava andshows additionalF/P points.

## Lower

| Note | Log feed ID | Robot X,Y | Heading / turret | Target RPM | Early aim error | Observation |
|---:|---|---|---|---:|---:|---|
| 1 | 1 | 34.35, 10.64 | -177.1 / 57.2° | 3050.1 | -4.2° | 4/4 |
| 2 | 2 | 15.97, 10.79 | -98.3 / -35.4° | 3179.0 | -4.6° | 1/4; +1.5X |
| 3 | 3 | 81.00, 7.50 | -91.1 / 23.6° | 3063.4 | -4.7° | 3/4; second slower/more arc |
| 4 | 4 | 108.01, 7.10 | -89.6 / 41.1° | 3265.5 | -2.1° | 4/4; +1X |
| 5 | 5 | 77.08, 10.12 | -94.0 / 25.0° | 3004.5 | -1.9° | 4/4 perfect |
| 6 | 6 | 42.36, 10.91 | -96.5 / -14.6° | 2992.3 | +0.4° | 4/4 perfect |
| 7 | 7 | 81.52, 10.60 | -41.7 / -22.4° | 3039.2 | -3.3° | 4/4; +1.5X |
| 8 | 8 | 32.68, 9.56 | -179.2 / 58.2° | 3076.9 | -2.2° | 3/3 good |
| 9 | 9 | 104.41, 10.60 | 1.3 / -47.2° | 3179.0 | -4.1° | 1/3; +3X; orientation suspected |
| 10 | 10 | 93.83, 14.54 | -0.1 / -49.6° | 3065.4 | -3.9° | 4/4; +2.5X |
| 11 | 11+12 | 91.54, 17.58 | 27.4 / -77.4° | 3008.3 | -4.7° | 2/4; +3X HELD |
| 12 | 13 | 91.92, 17.59 | -57.4 / 5.5° | 3015.3 | -0.6° | 2/2 good |
| 13 | 14 | 35.79, 21.43 | -174.4 / 49.5° | 2981.0 | -1.6° | 1/2 low; two-ball pattern question |
| 14 | 15 | 37.23, 15.99 | -94.0 / -23.6° | 3023.8 | -2.7° | 4/4 good |
| 15 | 16 | 90.01, 17.90 | -88.0 / 35.6° | 2992.3 | -0.6° | 3/4; +2X HELD |
| 16 | 18 | 104.91, 15.84 | -46.0 / 2.4° | 3178.9 | -0.4° | 3/4; +2X |
| 17 | 19 | 22.61, 17.99 | 135.7 / 89.2° | 3057.8 | -2.6° | 2/2 count issue |
| 18 | 21 | 88.79, 20.06 | 5.9 / -54.9° | 3017.4 | -4.1° | 0/2; +50RPM |
| 19 | 22 | 86.23, 18.88 | 31.2 / -83.4° | 3008.1 | -4.2° | 0/2; +50RPM |
| 20 | 23 | 101.95, 18.89 | -92.3 / 49.9° | 3105.5 | -1.9° | 0/1; +50RPM |
| 21 | 24 | 105.90, 15.93 | 2.6 / -44.9° | 3254.0 | -4.5° | 0/1; +3X |

## Upper

| Note | Log feed ID | Robot X,Y | Heading / turret | Target RPM | Early aim error | Observation |
|---:|---|---|---|---:|---:|---|
| 1 | 1 | 62.64, 130.27 | 81.8 / 2.8° | 2981.0 | -0.1° | 3/3 perfect |
| 2 | 2 | 39.14, 130.42 | 86.3 / 28.3° | 2992.3 | +2.4° | 2/2; +20RPM |
| 3 | 3 | 38.55, 130.79 | 172.8 / -55.8° | 2992.3 | +1.7° | 4/4 good |
| 4 | 4 | 19.58, 129.39 | 156.1 / -20.8° | 3179.0 | +2.2° | 3/4; -50RPM |
| 5 | 5 | 13.26, 128.74 | 88.6 / 49.8° | 3179.3 | +2.6° | 3/4; last short |
| 6 | 6 | 26.68, 126.71 | 45.3 / 84.1° | 3044.1 | +1.7° | 2/2 good |
| 7 | 7 | 76.78, 128.15 | 95.1 / -28.8° | 2981.0 | -0.3° | 4/4 perfect |
| 8 | 8 | 82.66, 131.33 | -2.5 / 61.9° | 2999.4 | +2.3° | 2/4; +50RPM |
| 9 | 9 | 84.75, 126.17 | 139.9 / -82.5° | 3009.9 | -0.2° | 3/3 good |
| 10 | 10 | 107.46, 126.54 | 87.3 / -45.5° | 3179.0 | -0.8° | 3/4; +1.5X |
| 11 | 11 | 100.10, 126.92 | -0.1 / 41.9° | 3125.5 | +1.2° | 4/4; +1.5X |
| 12 | 12 | 47.08, 125.09 | 77.6 / 28.6° | 2981.0 | +0.9° | 4/4; +33RPM trial |
| 13 | 13 | 31.97, 131.21 | 179.7 / -55.9° | 3049.1 | -0.8° | 4/4; optional+20 not applied |
| 14 | 14 | 63.45, 127.86 | 88.5 / -5.2° | 2981.0 | +2.3° | 4/4 perfect |
| 15 | 15 | 94.68, 120.90 | 75.4 / -31.6° | 2992.3 | +2.7° | 1/3; +3X |
| 16 | 16 | 98.86, 117.46 | 81.2 / -45.3° | 2992.3 | -0.7° | 2/4; +3X |
| 17 | 17 | 42.27, 127.31 | 86.5 / 25.9° | 2981.0 | +1.2° | 3/3; weird paths |
| 18 | 18 | 98.36, 119.39 | 2.0 / 35.3° | 2992.3 | +3.3° | 1/3; +4X |
| 19 | 19 | 96.11, 116.53 | -6.8 / 42.1° | 3004.4 | +2.9° | 0/2; +4X |

## Orientation evidence

Strongest same-session comparison: lower11(log11/12) versuslower12(log13):0.38in apart, robotheadings27.4/-57.4deg, turrettarget-77.4/+5.5deg. Earlytarget-minus-measured errors-4.7/-0.6deg, andoperator requests+3X in firstorientation while secondwasgood. This is genuine tracking/calibration orientation sensitivity evidence, not proofoffeed-entry effect. Avoid placing a blanket+3X at this sharedphysicalposition.

Lower11 atfeedstart encoderdisagreement2.02deg slightly exceeds existing2degtrustlimit, resetting integral. Extraangleassist contributes only~-.02deg duringfeed there. Do not blindlyloosen trust threshold: prior encoderreview identified mappingdisagreement requiringcalibration. Upper15/18/19 haveearlyerrors+2.7/+3.3/+2.9deg; upper16 missesright despite-.7deg, soaimmap/physicalgeometry also matters. Sign-aware assist intentionallydoesnot applypositive-error correction. NoPID/assist changeinthisimport.

## RPM, voltage and two-ball evidence

Lowerbattery is materiallylower:feeding filteredmean11.81V vsupper12.49V; minimumraw11.108/11.838V.4/482lowerfeeding sampleloops hitpower>=.99 versus0/430upper; this is not chronic saturation but limits headroom. Fieldside andbatterycondition areconfounded inthispair. Added50RPM is empiricaloperatorcalibration, notproofallshortnesscomesfromsetpoint.

MotorRPM remainsheldduringcommittedfeeding; do notuse the clearedinventorycount as a ball index. MeasuredRPM near upstream shooterbeamclear examples:upper2 about-35/+8RPM relativetotarget,upper6 -1/+42,upper17 -67/+19/+62. These supportoccasional recovery/upwardsequence. Counterexampleupper19 +39/-47, sofirstlow/secondhigh isnotuniversal. Lower13(log14) hasthreeclearcuesforoperator2balls, makingexactballindex ambiguous. These are upstream/cached speedcues, not measured launchvelocity; ballcontactcanalso cause the dip. Nofixedper-ballboost change made.

## Count evidence

Lower17(log19) startedtracked4 despiteoperator2ballvolley. Beforeit, countrose1->2->3, twointake-outtake resyncs retained3, thenan entryarrivalraised4. This traces a concrete recount/reverse history; beam model cannot establish physicalload byitself. Lower20(log23),reportedoneball,startedtracked2 andrequested3105RPM withoutoneball75bonus. A missedoneball classification couldcontributetoshortness. Existinglogdoesnotprovideindependentphysicalexitcounts; extra/chatteringbeamclears mean do notassertallperballRPMs. Nointake logic change inthismapimport.

## Validation

Buildpassed;76newintegratedimportchecks exacttarget/RPM offsets,unchangedY,sideisolation andheldneighborhood;27priorimport,175logging,1937independentRPMcurvechecks pass.7explorerchecks passwithJava/Node comparisons expandedto newcorrectioncenters andnearbypositions. Physicalsuccess stillrequiresnexttrial.

## Weighted follow-up and orientation geometry

User requests extra influence for deliberate latest data. Latest localcorrection/protection confidence4 versusolderlocalpoints1, used only between anchors; exactanchorvalues retained.16successful aim-supportpositions and20successfulRPM-supportpositions added. RPMsupport0 preservescurrentnormalbase lookup atsuccessfulspots instead of allowing nearby+20/+50patchestospill into them. Aim-supportstorespriorfield-trim contribution atsuccessfulspot, including oldupper17 -1.4ish contribution, sozero-supportdoesnot erase validpriorcorrection. Total33aim/29RPM patches. Bothpositionblendkernels use nearest-scaled inverse-square timesconfidence andradialweight, withradialcoveragefade. Configrecordsconfidence; modelmatches.114importchecks nowverify successfulpositions and4:1blend behavior;27priorimport,175logging,1937sidecurve,7explorer checks pass.

Geometry finding: regressionDistanceInches uses robotcenter to nominal(60,60)/(60,84), while turret fieldbearing uses forwardpivot+1.5in. Atfixedcenter,heading canchangeactualpivotdistance byup to3in. Lowerheldorientationpair nominalcenterdist52.86/53.08 butpivotdist53.13/54.58; upper2/3 center50.89/51.47,pivot52.22/52.28. This is not proof of feeding-entry sensitivity. Do not blindlyswitch theexistingempiricalmap inputtopivotdistance: previouslycalibratedpointsusedcenter andvariedheadings, so change needscontrolledtest/migration. NoRPMgeometry codechanged here.
