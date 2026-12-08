# Last December7 practice: pre-open gate, RPM and turret

Source Downloads/shot_detail (36).csv,session20261207_235202_724_Pickles2026Teleop_54dba70f.518.866seconds(8min39sec),10190rows,zero reported droppedrows.60sequence requests,58feed starts,2preparation cancellations. These are softwaresequences,not58confirmedphysicalvolleys orscoringresults. Ninefeedstarts have trackedstartcount0;seven ofthose(3,9,13,44,46,49,52) showbeammask0throughentiresampledfeeding. HeldRTrestarts areapprovedbehavior; donotnumbertheseasdistinctphysicalshotswithoutoperatornotes.

CONFIGconfirms PREOPEN_GATE_WHEN_FULL=true;gateprep.05sec;settledassisttrue,oldnegativeassistfalse,P.32/I.15,helpergain.35/cap1/deadband.75/dwell.1/maxencoderdisagreement3;TUNING_MODE=false. Analysis only,no robotcodechanged.

## Gate timing and movement evidence

All31count4starts hadgate_preopened_full=true and0mssequence-start-to-feed delay. Other27starts average92.2ms,median84.4ms. Previouscount4groups:log34mean95.9ms(n14),log35mean102.8ms(n11). This removes50msgatedelayplusloopquantization; itdoesnotmeasureRT-to-shot latency oractualgate travel. Otherpermissiongatesstillapply. No non-preopenedfour-ballcontrolgroup existsinthissession,soeffectonaccuracycannotbeisolatedfromthisfile.

Pre-openedgates werealreadyopenmedian2.557seconds/max16.045secondsbeforefeed. Capturedpreopenloops reportVELOCITYmodeandzeroappliedI/T/Fpowerfields; workingcodecommandsallthreevelocitytargets0. These CSVs donotcontainvelocitycommand/readbackcolumns,so motorrest is commanded,not independentlymeasured.31startframes markfeedingtrue/preopenflagstilltrue/appliedVELOCITY0 becausefeedstartsafterlastsubsystemoutputupdate; do nottreattheseone-frameownershiphandoffs asrunningfeederwhileidle.

Two shooterbeamblocked->cleartransitions whilepreopenedandnofiringrequest/noactivefeed:

-27.125s,robotmoving~25in/s,mask15->14;topbeamstaysclearuntilnextfeed~29.6s. Nextsample27.198smeasuredRPMdrops3043->2786 whiletargetchanges3041->3018; this supportspossibleballmovement/contactbutisnotverifiedlaunch. Masklater6includesanotherpositionclear; countremainslatched4. Inertia/ballmovementwithgateopenisplausible.
-102.611s,robotnearlystationary,mask15->14->15 by102.706s. Targetstable2981,measured3000->2957. Thiscanberattle/beamchatter,notproofballleft.

Becausegateisopenwhilecarrying/driving,preopeningdoesmorethanremove50mspause:itremovesthemechanicalblockerforseconds. Operatorobserveslessaccuracy;theseobservationssupporttestingoldclosed-idlebehavioragain. No logaloneestablishesmade/missedshotoruncommandedlaunch.

## RPM comparison with equal trackedloads

Deduplicatedcapturedfeedingloopsduringfirst1secondofeachsequence; eachsequenceequalweight. RPMSD is measured-minus-targetvariation,notballvelocity. Targetholdspan is0RPMforevery58feeds.

| Log | Count4sequences | Mean within-volley RPM SD | Mean first350ms RPM error | Mean filteredvoltage |
|---|---:|---:|---:|---:|
|34|14|86.0RPM|-28.4RPM|11.83V|
|35|11|87.5RPM|-35.9RPM|12.49V|
|36|31|83.8RPM|-33.8RPM|11.80V|

Feedstartmeasured-minus-targetmean+17.8RPM fornewfourballgroup; prior34+8.3,35+19.8. No obviousnewunderspeedatfeedstartornumericalRPMvariabilitypenalty. Averagingallnew58feedswouldmisleadbecauseempty/lowloadsequenceshave muchsmallerSD. Voltage/poses/mapsandturretchangesconfoundhistoricalcomparison. DonotretuneRPM/boostsolelyfromthisfile;upstreambeamscannotassignexactlaunchRPM.

Firstshooterbeamclearafterfeeding,count4:median198msnew(n31),221mslog34(n14),179mslog35(n11). Gatepreopenmakesrequest->feedfaster,butdoesnotestablishmoreuniformphysicalballspacing. Nofreshoperatorpervolleyresultsareprovided,so noscorecomparisonormapedits.

## Turret correction

Latestfeeding meanabsoluteerrorpersequence2.17deg(all58),fourball2.04deg. Early(first350ms)absoluteerrorbycontrollertargetangle:

| Region | Sequences | Mean early absoluteerror | Mean absolute helper contribution duringfeed |
|---|---:|---:|---:|
|below-45deg|10|3.67deg|.06deg|
|center+/-30deg|22|1.76deg|.14deg|
|above+30deg|16|1.35deg|.07deg|

The bins exclude the intermediate negative-angle band between-45and-30degrees; they do not include everysequence. Unequalposes/loadsandturningafterballspassagepreventphysicalaimaccuracyclaim. Somebadregionsremain3-4degwhileothersequences<1deg. Forfourball5/6/7/19/20/32/34,earlyhelperstatesoftenCHASSIS_MOTION/TURRET_MOVING/SETTLING,withveryfewCORRECTINGframes. Althoughmeanspeedonly~.3-.5in/s,yawmean~1.5-2.7deg/s,briefexcursionsabovehelperlimits1in/s/3deg/srestart.1secdwellandclearthecorrection. This isdifferentfromprior2degintegraltrustblock; nohelperENCODER_DISAGREEMENTstateappearsinthisrun. Do notclaimencodertrustthresholdisthemainnewblocker.

Examples:19earlyerror-3.5deg,earlystates3motion/1turretmoving/6settling/no correcting;18earlyerror+.2degandwithindeadband;40earlyerror-3.8deg,commonerror-3.67,helper~-.64degmeanactive. Helperworkswhereeligiblebutdoesnoteliminatebias. Feedbackmeasurementisnotexternalphysicalalignmentmeasurement.

## Recommendation

FirstA/Btrial:restorePREOPEN_GATE_WHEN_FULL=false,leaveweightedmaps,RPM/boostandnewturretcorrectionunchanged. Usematchedpose,heading,knownfourballloadandbatterycondition,alternateatleastseveralvolleyswithoperatoroutcomes. Thisrestoremechanicalcontainmentandoldgatepause;changingonlypostRTdelaywhileleavinggateopenduringdrivingwouldnotaddresspossibleidleballmovement.

Separatefollow-upaftergatecomparison:retainboundedlearnedhelperthroughbriefmotion/noisewithoutaccumulating,insteadofimmediatelyclearingeverytime,withlargemotion/untrustedreadingsstillclearing. Needboundedtransitiontests andnewlog; donotblindlyraiseP/trustlimits. No changeimplementedinthisanalysis.
