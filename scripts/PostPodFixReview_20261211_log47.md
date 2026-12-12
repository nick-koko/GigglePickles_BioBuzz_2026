# Post-pod-fix practice review — log47

User secured previouslylooseodometrypod andreportsbettershooting. Filesmatch10/detail47 areone209.93s sessionwith26fedsequences. No malformed/droppedrows. Finalallzero pose/encodersample excludedasstop-adjacent; lastconsistentpose112.72,120.59,70.69°. No return-to-startaccuracyclaim.

## Turret

Meanabsoluteerrorwhilefeeding1.63° versus2.31° inpreviouspractice43 (~30%lower). Differentposes/loads,soobservationalcomparison.95thpercentileabsoluteerror4.00°. Meanabsoluteencoderdisagreement0.43°. No latchedfallback/feedtrimclamp. Worstmeanvolley27:−4.04° at112.71,120.58,H70.8; volleys14/18/11 about−3.25/−2.75/−2.53°. Calibrationlooksuseful; residualsremainunderload/aftertravel. Icap7enabledbutmaxIinfeed0.84° dueexistingmotion/targetresets.

## Shooter

TargetRPMheldconstantthroughall26fedsequences. Overallmeanmeasured-minus-target+0.9RPM,standarddeviation88.7RPM.71.7%within±100,90.2%within±150. Worsttrough−235RPM,rebound+212RPM. Previouspractice43 variation88.4RPMstd,soflywheelrecoveryhasnotmateriallychangedwithpodfix. DonotinterpretmeanRPMasonlyaccuracymeasure oruseRPMdropsasconfirmedballrelease/scores.

SelectedfeedpowersI/T/F0.4/0.4/0.3;singleballfeeder0.6. GradualaimcompensationOFF;constant−0.5Xremains.

## Recommendation

Keepcurrentcalibration/gainswhileconfirmingphysicalreturnaccuracywithsecuredpod. No broadmaporRPMchangejustifiedbythisrunalone. Collectobservedmissdirection/short-longpervolley,especially27/14/18,beforemapedits. NextremainingrepeatabilitytargetisloadedRPMsag/rebound,reviewwithactualscores/loadcounts. A turretphysical-referencecheckunderfeedcanseparatebarreltrackingfromballlaunchvariation. No robotcodechanged.

| Sequence | Time(s) | X,Y | Mean turret error | RPM error min/max |
|---|---:|---|---:|---:|
| 1 | 4.6 | 60.95,130.22 | -0.77° | -159/+141 |
| 3 | 11.0 | 37.06,128.18 | -1.71° | -157/+143 |
| 4 | 16.9 | 37.37,128.15 | -2.38° | -195/+147 |
| 5 | 24.7 | 48.53,16.28 | +0.05° | -152/+105 |
| 6 | 35.6 | 46.58,11.80 | -0.94° | -160/+98 |
| 7 | 38.4 | 47.05,9.74 | -0.67° | -153/+190 |
| 8 | 46.0 | 76.58,128.21 | +0.17° | -152/+148 |
| 9 | 55.8 | 77.88,127.55 | -2.54° | -173/+212 |
| 10 | 61.3 | 78.18,7.99 | -1.92° | -135/+122 |
| 11 | 69.2 | 54.03,11.67 | -2.53° | -178/+122 |
| 12 | 74.1 | 61.48,128.77 | -0.50° | -169/+173 |
| 13 | 82.6 | 68.82,129.58 | -1.79° | -195/+190 |
| 14 | 91.4 | 73.67,10.70 | -3.25° | -164/+136 |
| 15 | 103.0 | 25.24,12.44 | -1.49° | -235/+151 |
| 16 | 114.2 | 32.62,131.16 | -1.62° | -174/+126 |
| 17 | 124.8 | 75.66,126.53 | -1.87° | -152/+105 |
| 18 | 138.9 | 51.96,10.80 | -2.75° | -194/+148 |
| 19 | 151.4 | 80.10,8.89 | -1.48° | -135/+165 |
| 20 | 161.4 | 45.13,132.58 | -0.57° | -164/+93 |
| 21 | 162.6 | 45.13,132.58 | -0.29° | +8/+93 |
| 22 | 171.6 | 90.75,124.55 | -1.71° | -164/+136 |
| 23 | 188.0 | 2.17,13.04 | -1.04° | -180/+120 |
| 24 | 189.2 | 3.21,12.91 | -0.94° | -223/+163 |
| 25 | 194.7 | 3.54,15.56 | -2.02° | -223/+77 |
| 26 | 195.9 | 3.91,15.47 | -1.81° | -180/+163 |
| 27 | 206.0 | 112.71,120.58 | -4.04° | -179/+78 |


December11 post-pod-fix RPM trial: RUNNING_SLEW_DOWN_PER_SECOND=6.0 (previous3.0). Log47 shows71feedingframes above target+50RPM where actualpower exceeded request because finaloutputfalllimit wasbinding. Change allows0.30 ratherthan0.15 powerreduction per50ms. TargetRPM/map/feed/assistgain/cap/fall/support0.12 and rise rates unchanged. Sharedrunningdownlimitcanapplytoautonomouswhenactualoutputisnotoverride-bypassed; startupdown6unchanged. ShooterConfiguration2026Test checks default,feedingactualreductionandpostboostwithdrawal at6; earlier3-specificexpectations updated. Rollback3.0 ifrecovery worsens. Physicalbenefit requiresnextpractice log.


December11 second-ball-long trial: FEEDING_LOAD_SUPPORT_POWER reduced0.12→0.09. Appliedthroughoutfeeding inopted-inTeleOprecovery,notper-ballindex; targetRPMheld,map/feed/turret/reactivegain0.0015/cap0.25/rise4/fall4unchanged. Fasteractualpowerwithdrawal6/s retained. Aimto reduce recoveryrebound; effectneedsnewlog/shotobservations,notconfirmedbypriorlog47whichpredatesbothrecoverychanges. Existingchecksverifycombinedassist0.2025at100RPMdeficit,0.09attarget,0.045at25RPMoverspeed,tapertozeroat50. Rollback0.12ifloadedshotsbecomeshort. Legacyautonomouswithoutrecoveryopt-in unaffectedbythissupportparameter. Diagramdataregenerated.
