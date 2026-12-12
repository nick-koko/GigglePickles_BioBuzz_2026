# Three-minute driving tests — logs45/46

Files paired by session ID, not download order. No code changed.

| Run | Duration | Start X,Y | End X,Y | X change | Heading change | End tracking error |
|---|---:|---|---|---:|---:|---:|
| Side-to-side, mostly robot heading -90 | 187.2s | 54.18, 8.75 | 54.90, 27.90 | +0.72in | +9.08° | +0.81° |
| Forward/backward, mostly robot heading 180 | 197.2s | 54.18, 8.75 | 41.95, 15.70 | -12.23in | -8.38° | +0.37° |

User physical estimate: both end about5in tofieldright of autonomous start, with roughlysameheading/slightlyoff. Against that estimate, side-to-side Xdiscrepancy isabout−4.28in, forward/back Xdiscrepancy about−17.23in. These are approximate external observations, not precise measured calibration. User explicitly confirms real Ytravel awayfromwall in side-to-side test, so the19.15inYincrease cannot be classifiedasdrift.

Verified CONFIG: servozero−2.690,absolute−117.0507,P0.43,KI0.15,Icap7,constantAimX−0.5,elapsedoffsetOFF. No sustained encoderfallback. Stable endpointsensorsagree~0.23°side-to-side/~0.06°forward-back; turret trackingerror~0.81°/~0.37°. Existing calibration helps turret follow its computedtarget; it does not verify calculatedfieldaim.

The final forward/back frame abruptly returns zero rawquadrature and zeroanalog whilepose unchanged, producing82.7°disagreement. Immediately preceding frames areconsistent and normal. Exclude this isolated stop-adjacent sample from steadyendpoint analysis; do not claim sustained sensorfault fromit.

No abrupt reset toknownGP2Back pose isapparent intrajectory. Some positionsteps look fasterthanphysicalspeed if compared with singleframe dt, but adjacentloopperiods show samplelag/catchup; this is not byitself evidence of a physicalpose teleport. RawPinpoint sampletimestamps/status are missing.

Conclusion: large Xposeerror is supported inforward/back run if userendpoint estimate iscorrect; tests do notidentifyrootcause orjustify fixedlefttrim, yawscale, or podoffsetchanges. Side-to-side run has smaller Xdifference and substantial physicalYtravel. Headingdifferences may include actualstopangle variation. Prioritize read-onlyrawPinpoint X/Y/heading,encoderpodcounts,device status/timestamps and allpose-resetevents alongsidePedro pose. Addindependentendposition/headingmarks toseparate deviceintegration fromsoftwaretransforms. Keep calibratedturret settings and measuredpodoffsets unchanged.
