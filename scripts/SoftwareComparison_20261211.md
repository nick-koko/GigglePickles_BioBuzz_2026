# Software comparison — December9 baseline and December10 logs

No code changes during this investigation. No identifiedDecember9 matchlog isavailable; user permits earlierDecember10 asalternativegoodbaseline. December8log38 isalsoavailable.

## Before recent troubleshooting changes

December10 sessions18:09:56 and18:39:02 have identical recordedbuild8dfeb8468275-5c8bb92c2189 and identical CONFIG payloads. Thus no recorded software/settings change explains differences between those runs. This doesnot prove hardware: runtimeconditions, unlogged liveedits, position/heading errors, physicalmechanismresponse and calibration/handoff differ.

Both restore autonomous turret references, but learnedservozero differs:18:09−4.97663°,18:39−1.36168° (3.61495°difference). Each remains fixed within itsrun. This isdifferent startingmapping, not proof that either mapping iswrong or that azero changed gradually midmatch. Existing auto-startup/handoff calculation predates latestbench calibration.

## Current versus earlier deployed profile

CurrentP0.43 vs0.32; maxI7 vs4; absolute−117.0507 vs−117; servo−2.690 vs−3.737. Newconstant−0.5TargetX. Gradual correctionOFF inlatest43/45/46. These arelater troubleshooting changes and cannot solelyexplain firstreports occurringbeforethem.

EarlierDecember10 CONFIG has ENABLE_WALL_HALF_MIX_TRIAL, ENABLE_HEADING_AIM_X_TRIAL (2in cosine), center/lowerlocalwall adjustments and additionalregionalRPMsettings that areabsent incurrentbuild. Earliermappedfeeder0.4 vscurrent0.3; singleballRPMbonus42 vscurrent75. Positionfieldtrimcount37→33; positionRPMtrims34→29. This establishes deployment/profiledifferences, not theircause. Earlieruncommittedsourceprofile isnot fullycaptured inGit history; do notattribute disappearance toa specificmergewithout evidence. Bothprofilesrecordsame82baseAimXrows; thecomposition andlocalrowsdiffer.

Pictureinteriorblend0.25, predictionenabled and pivot+1.5remainunchanged. They areexistingexperiments, not newlyenabled explanation foronset. Constants.java, GlobalRobotData anddependencybuildfiles have nodiff againstDecember9commit8dfeb84. December10commit2023fc2 changespartnerautonomous/LED/testdocs, notthese localization/aimsources.

## Interpretation

Do not conclude a mechanical/electricalfailure fromidenticalcode, or softwarecausality fromlaterretuning. Preserve verifiedcalibration andavoidmoremap/gainchanges. Nextcontrolledcomparison should lograwPinpoint pose/counts/status withPedro pose andallresetevents, plus explicitstartup/reference outcome andprecise physicalendpoint. Thisdistinguishes sensor/deviceintegration, posehandling and physicalturretresponse. Batteryvoltagealone doesnotmeasurePinpoint/servo rails orprove electricalhealth.
