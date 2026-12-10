within ModelicaCPSLibrary.Systems.Sensing.GNSS.VendorConfig;
model M9N "M9N SPG 4.04 receiver configuration over measured GNSS values"
  extends ModelicaCPSLibrary.Systems.Sensing.GNSS.VendorConfig.PartialModel;

  // These parameters are the initial settings. Receiver commands change live state below.
  parameter Real samplePeriod(unit="s")=0.2 "CFG-RATE-MEAS with CFG-RATE-NAV=1";
  parameter Integer timeReference=1 "CFG-RATE-TIMEREF: 0 UTC, 1 GPS";
  parameter Integer messageRates[9]={0,1,0,0,0,0,0,0,0}
    "UART1 CFG-MSG rates: NAV-DOP, NAV-PVT, NAV-TIMEGPS, NAV-POSLLH, NAV-STATUS, NAV-VELNED, MON-HW, MON-HW2, TIM-TM2";
  parameter Real pdopLimit=3 "CFG-NAVSPG-OUTFIL_PDOP, in DOP units";
  parameter Real staticHoldSpeedThreshold(unit="m/s")=0 "CFG-MOT-GNSSSPEED_THRS; 0 disables static hold";
  parameter Real staticHoldMaxDistance(unit="m")=0 "CFG-MOT-GNSSDIST_THRS; choose a positive distance when enabled";
  parameter Integer trackingChannels=32 "Read-only CFG-GNSS channel counts; undocumented placeholder";

  parameter Real reportedPdop=2 "Controlled scenario, not a satellite-geometry solution";
  parameter Real reportedHdop=reportedPdop/sqrt(2) "Scenario; must not exceed reportedPdop";
  parameter Real reportedTdop=1 "Scenario time DOP";
  parameter Integer gpsWeek=2400 "Scenario GPS week at simulation time zero";
  parameter Integer leapSeconds=18 "Scenario GPS-UTC offset";
  output Real navPvt[26](each start=0,each fixed=true) "Acquisition bookkeeping, NAV-PVT, emission mask, NAV-DOP and NAV-TIMEGPS fields";
  input Real configCommand[20]=zeros(20) "Decoded request; layout in docs/m9n.md";
  output Real configResponse[20](each start=0,each fixed=true) "Completed request and readback; layout in docs/m9n.md";
protected
  constant Integer DYNAMIC=0, WAIT=1, STATIC=2;
  // Figure 3 factors depend on the same speed-accuracy fixture sent in NAV-PVT.
  final parameter Real speedAccuracy(unit="m/s")=0.1;
  final parameter Integer initialPeriod=integer(1000*samplePeriod+0.5) "Milliseconds";
  final parameter Integer initialOffset=mod(1000*leapSeconds*(1-timeReference),initialPeriod);
  Integer commandId(start=0,fixed=true)=integer(configCommand[1]);
  Integer commandClass=integer(configCommand[2]);
  Integer commandMessage=integer(configCommand[3]);
  Integer commandOperation=integer(configCommand[4]);
  discrete Real liveDynamicModel(start=0,fixed=true);
  discrete Real liveMinElevation(start=5,fixed=true);
  discrete Real livePdopLimit(fixed=false);
  discrete Real liveStaticHoldSpeedThreshold(fixed=false);
  discrete Real liveStaticHoldMaxDistance(fixed=false);
  discrete Integer liveMeasurementPeriod(fixed=false) "Milliseconds";
  discrete Integer liveNavigationRatio(start=1,fixed=true);
  discrete Integer liveTimeReference(fixed=false);
  discrete Integer liveRates[9](each fixed=false);
  discrete Integer rateVersion(start=0,fixed=true) "Changes when the navigation grid changes";
  discrete Real requestId(start=0,fixed=true) "Last valid processed ID; zero only before the first command";
  discrete Integer requestMask(start=0,fixed=true);
  discrete Integer slot(start=0,fixed=true) "Index into liveRates of a CFG-MSG target; zero if unmodeled";
  discrete Integer slotRate(start=0,fixed=true);
  discrete Integer epoch(start=0,fixed=true);
  Boolean setDynamicModel(start=false,fixed=true), setMinElevation(start=false,fixed=true);
  Boolean setPositionMask(start=false,fixed=true), setStaticHold(start=false,fixed=true);
  Boolean supportedWrite(start=false,fixed=true);
  Boolean wholeFields(start=false,fixed=true);
  discrete Integer periodMs(start=initialPeriod,fixed=true);
  discrete Integer gridOffset(start=0,fixed=true);
  discrete Real nextAcquisition(start=initialOffset/1000,fixed=true);
  discrete Integer holdState(start=DYNAMIC,fixed=true);
  discrete Real heldPosition[3](each start=0,each fixed=true,each unit="m");
  discrete Real previousVelocity[3](each start=0,each fixed=true,each unit="m/s");
  discrete Boolean havePreviousVelocity(start=false,fixed=true);
  discrete Real estimatedAcceleration(unit="m/s2",start=0,fixed=true);
  discrete Boolean solutionAccepted(start=false,fixed=true) "Whether the solution passes this subset's PDOP check";
  discrete Real reportedPosition[3](each start=0,each fixed=true);
  discrete Real reportedVelocity[3](each start=0,each fixed=true);
  discrete Real groundSpeed(start=0,fixed=true);
  Real estimatedSpeed(unit="m/s");
  Real entryAccelerationFactor(unit="1/s")=if speedAccuracy>2*liveStaticHoldSpeedThreshold then 0.6 else 0.4;
  Real exitAccelerationFactor(unit="1/s")=if speedAccuracy>2*liveStaticHoldSpeedThreshold then 1 else 0.7;
  Real exitSpeedFactor=if speedAccuracy>2*liveStaticHoldSpeedThreshold then 3 else 2;
initial equation
  // Read initial settings during initialization, including pre-init FMU overrides.
  pre(livePdopLimit)=pdopLimit;
  pre(liveStaticHoldSpeedThreshold)=staticHoldSpeedThreshold;
  pre(liveStaticHoldMaxDistance)=staticHoldMaxDistance;
  pre(liveMeasurementPeriod)=initialPeriod;
  pre(liveTimeReference)=timeReference;
  pre(liveRates)=messageRates;
  assert(samplePeriod>=0.04 and samplePeriod<=65.535 and
    abs(1000*samplePeriod-floor(1000*samplePeriod+0.5))<1e-6,
    "M9N navigation period must be whole milliseconds and not exceed 25 Hz");
  assert(timeReference==0 or timeReference==1, "M9N subset aligns epochs to UTC or GPS time only");
  assert(min(messageRates)>=0 and max(messageRates)<=255 and
    messageRates[4]==0 and messageRates[5]==0 and messageRates[6]==0,
    "M9N rates are U1; NAV-POSLLH, NAV-STATUS and NAV-VELNED output is unmodeled");
  assert(reportedPdop>=0 and reportedPdop<=655.35,
    "M9N scenario PDOP must fit the NAV-PVT U2 field scaled by 0.01");
  assert(reportedHdop>=0 and reportedHdop<=reportedPdop and reportedTdop>=0 and
    sqrt(reportedPdop^2+reportedTdop^2)<=655.35,
    "M9N scenario DOPs must satisfy HDOP<=PDOP and fit NAV-DOP U2 fields");
  assert(gpsWeek>=0 and gpsWeek<=32000 and leapSeconds>=-128 and leapSeconds<=127,
    "M9N scenario week and leap seconds must fit NAV-TIMEGPS");
  assert(trackingChannels>=4 and trackingChannels<=255, "M9N CFG-GNSS channel count must fit U1");
  assert(pdopLimit>=0.1 and pdopLimit<=6553.5 and
    abs(10*pdopLimit-floor(10*pdopLimit+0.5))<1e-8,
    "M9N PDOP limit requires a positive U2 value scaled by 0.1, in [0.1,6553.5]");
  assert(staticHoldSpeedThreshold>=0 and staticHoldSpeedThreshold<=2.55 and
    abs(100*staticHoldSpeedThreshold-floor(100*staticHoldSpeedThreshold+0.5))<1e-8,
    "M9N static-hold speed requires U1 scaled by 0.01 m/s, in [0,2.55]");
  assert(staticHoldMaxDistance>=0 and staticHoldMaxDistance<=65535 and
    staticHoldMaxDistance<=floor(staticHoldMaxDistance),
    "M9N static-hold distance requires an integer U2 value in [0,65535] m");
  assert(staticHoldSpeedThreshold<=0 or staticHoldMaxDistance>0,
    "M9N enabled static hold requires a positive distance; firmware-default distance is unmodeled");
equation
  assert(noEvent((configCommand[1]>=1 and configCommand[1]<=2147483647 and
    abs(configCommand[1]-floor(configCommand[1]))<=0) or
    (abs(configCommand[1])<=0 and abs(requestId)<=0)),
    "M9N command ID must be an integer in [1,2147483647]; zero is the initial idle value");
  // Inputs already include antenna mounting and physical biases.
  estimatedSpeed=sqrt(measuredVelocity*measuredVelocity);
  when {initial(),change(epoch)} then
    position=reportedPosition;
    velocity=reportedVelocity;
  end when;
algorithm
  when change(commandId) then
    requestMask:=integer(configCommand[5]);
    wholeFields:=abs(configCommand[5]-floor(configCommand[5]))<1e-8 and abs(configCommand[6]-floor(configCommand[6]))<1e-8 and
      abs(configCommand[7]-floor(configCommand[7]))<1e-8 and abs(configCommand[8]-floor(configCommand[8]))<1e-8 and abs(configCommand[9]-floor(configCommand[9]))<1e-8;
    slot:=if not wholeFields then 0
      elseif integer(configCommand[5])==1 and integer(configCommand[6])==4 then 1
      elseif integer(configCommand[5])==1 and integer(configCommand[6])==7 then 2
      elseif integer(configCommand[5])==1 and integer(configCommand[6])==32 then 3
      elseif integer(configCommand[5])==1 and integer(configCommand[6])==2 then 4
      elseif integer(configCommand[5])==1 and integer(configCommand[6])==3 then 5
      elseif integer(configCommand[5])==1 and integer(configCommand[6])==18 then 6
      elseif integer(configCommand[5])==10 and integer(configCommand[6])==9 then 7
      elseif integer(configCommand[5])==10 and integer(configCommand[6])==11 then 8
      elseif integer(configCommand[5])==13 and integer(configCommand[6])==3 then 9 else 0;
    setDynamicModel:=mod(requestMask,2)==1;
    setMinElevation:=mod(div(requestMask,2),2)==1;
    setPositionMask:=mod(div(requestMask,16),2)==1;
    setStaticHold:=mod(div(requestMask,64),2)==1;
    supportedWrite:=commandOperation==1 and (
      (commandClass==6 and commandMessage==36 and
      requestMask==mod(requestMask,4)+16*mod(div(requestMask,16),2)+64*mod(div(requestMask,64),2) and
      (not setDynamicModel or (abs(configCommand[6])<1e-8 or
        (configCommand[6]>=2 and configCommand[6]<=9 and abs(floor(configCommand[6])-configCommand[6])<1e-8))) and
      (not setMinElevation or (configCommand[10]>=-128 and configCommand[10]<=127 and
        abs(floor(configCommand[10])-configCommand[10])<1e-8)) and
      (not setPositionMask or (configCommand[11]>0 and configCommand[11]<=6553.5 and
        abs(10*configCommand[11]-floor(10*configCommand[11]+0.5))<1e-8 and abs(configCommand[13]-100)<1e-8)) and
      (not setStaticHold or (configCommand[15]>=0 and configCommand[15]<=2.55 and
        abs(100*configCommand[15]-floor(100*configCommand[15]+0.5))<1e-8 and
        configCommand[19]>=0 and configCommand[19]<=65535 and abs(floor(configCommand[19])-configCommand[19])<1e-8 and
        (configCommand[15]<=0 or configCommand[19]>0))))
      or (commandClass==6 and commandMessage==1 and slot>0 and wholeFields and
        (integer(configCommand[7])==1 or integer(configCommand[7])==6) and configCommand[9]<=0 and
        configCommand[8]>=0 and configCommand[8]<=255 and (slot<4 or slot>6 or configCommand[8]<=0))
      or (commandClass==6 and commandMessage==8 and wholeFields and configCommand[5]>=25 and configCommand[5]<=65535 and
        configCommand[6]>=1 and configCommand[6]<=127 and configCommand[5]*configCommand[6]>=40 and
        (integer(configCommand[7])==0 or integer(configCommand[7])==1))
      or (commandClass==6 and commandMessage==9 and wholeFields and configCommand[5]<=0 and configCommand[7]<=0));
    liveDynamicModel:=if supportedWrite and commandMessage==36 and setDynamicModel then configCommand[6] else pre(liveDynamicModel);
    liveMinElevation:=if supportedWrite and commandMessage==36 and setMinElevation then configCommand[10] else pre(liveMinElevation);
    livePdopLimit:=if supportedWrite and commandMessage==36 and setPositionMask then configCommand[11] else pre(livePdopLimit);
    liveStaticHoldSpeedThreshold:=if supportedWrite and commandMessage==36 and setStaticHold then configCommand[15] else pre(liveStaticHoldSpeedThreshold);
    liveStaticHoldMaxDistance:=if supportedWrite and commandMessage==36 and setStaticHold then configCommand[19] else pre(liveStaticHoldMaxDistance);
    liveRates:={if supportedWrite and commandMessage==1 and slot==1 then integer(configCommand[8]) else pre(liveRates[1]),
      if supportedWrite and commandMessage==1 and slot==2 then integer(configCommand[8]) else pre(liveRates[2]),
      if supportedWrite and commandMessage==1 and slot==3 then integer(configCommand[8]) else pre(liveRates[3]),
      if supportedWrite and commandMessage==1 and slot==4 then integer(configCommand[8]) else pre(liveRates[4]),
      if supportedWrite and commandMessage==1 and slot==5 then integer(configCommand[8]) else pre(liveRates[5]),
      if supportedWrite and commandMessage==1 and slot==6 then integer(configCommand[8]) else pre(liveRates[6]),
      if supportedWrite and commandMessage==1 and slot==7 then integer(configCommand[8]) else pre(liveRates[7]),
      if supportedWrite and commandMessage==1 and slot==8 then integer(configCommand[8]) else pre(liveRates[8]),
      if supportedWrite and commandMessage==1 and slot==9 then integer(configCommand[8]) else pre(liveRates[9])};
    slotRate:=if slot==1 then liveRates[1] elseif slot==2 then liveRates[2] elseif slot==3 then liveRates[3] elseif slot==4 then liveRates[4] elseif slot==5 then liveRates[5] elseif slot==6 then liveRates[6] elseif slot==7 then liveRates[7] elseif slot==8 then liveRates[8] elseif slot==9 then liveRates[9] else 0;
    liveMeasurementPeriod:=if supportedWrite and commandMessage==8 then integer(configCommand[5]) else pre(liveMeasurementPeriod);
    liveNavigationRatio:=if supportedWrite and commandMessage==8 then integer(configCommand[6]) else pre(liveNavigationRatio);
    liveTimeReference:=if supportedWrite and commandMessage==8 then integer(configCommand[7]) else pre(liveTimeReference);
    rateVersion:=if liveMeasurementPeriod*liveNavigationRatio<>pre(liveMeasurementPeriod)*pre(liveNavigationRatio) or
      liveTimeReference<>pre(liveTimeReference) then pre(rateVersion)+1 else pre(rateVersion);
    configResponse:=if commandClass==10 and commandMessage==4 and commandOperation==0 then
      // Fixed product identity: hardware digits, CORE version, protocol version,
      // and M9N module family. The encoder marks the build as emulated.
      {configCommand[1],10,4,1,190000,4,4,32,1,9,0,0,0,0,0,0,0,0,0,0}
    elseif commandClass==6 and commandMessage==0 and commandOperation==0 then
      // Current UART1 fixture: 230400 baud, 8N1, UBX input/output only.
      {configCommand[1],6,0,1,1,0,2240,230400,1,1,0,0,0,0,0,0,0,0,0,0}
    elseif commandClass==6 and commandMessage==1 and commandOperation==0 then
      {configCommand[1],6,1,if slot>0 then 1 else 4,configCommand[5],configCommand[6],
        0,slotRate,0,0,0,0,0,0,0,0,0,0,0,0}
    elseif commandClass==6 and commandMessage==8 and commandOperation==0 then
      {configCommand[1],6,8,1,liveMeasurementPeriod,liveNavigationRatio,liveTimeReference,0,0,0,0,0,0,0,0,0,0,0,0,0}
    elseif commandClass==6 and commandMessage==62 and commandOperation==0 then
      {configCommand[1],6,62,1,0,trackingChannels,trackingChannels,6,
        0+2^24+2^32+65536*trackingChannels,
        1+2^24+2^32+65536*trackingChannels,
        2+2^24+2^32+65536*trackingChannels,
        3+2^24+2^32+65536*trackingChannels,
        5+2^24+2^32+65536*trackingChannels,
        6+2^24+2^32+65536*trackingChannels,0,0,0,0,0,0}
    elseif commandClass==6 and commandMessage==36 then
      {configCommand[1],6,36,if commandOperation==0 then 1 elseif supportedWrite then 2 else 4,
        0,liveDynamicModel,3,0,1,liveMinElevation,livePdopLimit,25,100,350,
        liveStaticHoldSpeedThreshold,60,0,0,liveStaticHoldMaxDistance,0}
    else
      {configCommand[1],configCommand[2],configCommand[3],if supportedWrite then 2 else 4,
        0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
    // Preserve the last valid ID so a later zero cannot look like startup idle.
    requestId:=if configCommand[1]>=1 and configCommand[1]<=2147483647 and
      abs(configCommand[1]-floor(configCommand[1]))<=0 then configCommand[1] else pre(requestId);
  end when;

algorithm
  when {initial(),time>=pre(nextAcquisition),change(rateVersion)} then
    periodMs:=liveMeasurementPeriod*liveNavigationRatio;
    gridOffset:=1000*leapSeconds*(1-liveTimeReference)-periodMs*integer(floor(1000*leapSeconds*(1-liveTimeReference)/periodMs));
    if time>=pre(nextAcquisition) then
      epoch:=pre(epoch)+1;
      // Approximate the receiver's unpublished motion estimates using raw 3D P/V.
      // The first sample supplies history; two later quiet samples enter STATIC.
      estimatedAcceleration:=if pre(havePreviousVelocity) then
        sqrt((measuredVelocity-pre(previousVelocity))*(measuredVelocity-pre(previousVelocity)))/max(time-pre(navPvt[2]),0.001) else 0;
      previousVelocity:=measuredVelocity;
      havePreviousVelocity:=true;
      // Equality rejects. Invalidity also releases static hold; fixType stays 3D.
      solutionAccepted:=reportedPdop<livePdopLimit;
      holdState:=if liveStaticHoldSpeedThreshold<=0 or not solutionAccepted or not pre(havePreviousVelocity) then DYNAMIC
        elseif pre(holdState)==STATIC then
          if estimatedAcceleration>exitAccelerationFactor*liveStaticHoldSpeedThreshold or
            estimatedSpeed>exitSpeedFactor*liveStaticHoldSpeedThreshold or
            sqrt((measuredPosition-pre(heldPosition))*(measuredPosition-pre(heldPosition)))>liveStaticHoldMaxDistance
          then DYNAMIC else STATIC
        elseif estimatedAcceleration<entryAccelerationFactor*liveStaticHoldSpeedThreshold and
          estimatedSpeed<liveStaticHoldSpeedThreshold then
          if pre(holdState)==WAIT then STATIC else WAIT
        else DYNAMIC;
      heldPosition:=if holdState==STATIC and pre(holdState)<>STATIC then measuredPosition else pre(heldPosition);
      reportedPosition:=if holdState==STATIC then heldPosition else measuredPosition;
      reportedVelocity:=if holdState==STATIC then zeros(3) else measuredVelocity;
      groundSpeed:=sqrt(reportedVelocity[1]^2+reportedVelocity[2]^2);
      navPvt:={epoch,
        time,
        noEvent(mod(floor(1000*time+0.5),604800000)),
        3,
        if solutionAccepted then 1 else 0,
        10,
        1,
        1,
        speedAccuracy,
        reportedPdop,
        groundSpeed,
        if groundSpeed>0 then mod(atan2(reportedVelocity[2],reportedVelocity[1])*180/Modelica.Constants.pi,360) else 0,
        180,
        0,
        (if liveRates[2]>0 and epoch-1==max(liveRates[2],1)*integer(floor((epoch-1)/max(liveRates[2],1))) then 1 else 0)+
        (if liveRates[1]>0 and epoch-1==max(liveRates[1],1)*integer(floor((epoch-1)/max(liveRates[1],1))) then 2 else 0)+
        (if liveRates[3]>0 and epoch-1==max(liveRates[3],1)*integer(floor((epoch-1)/max(liveRates[3],1))) then 4 else 0)+
        (if liveRates[7]>0 and epoch-1==max(liveRates[7],1)*integer(floor((epoch-1)/max(liveRates[7],1))) then 8 else 0)+
        (if liveRates[8]>0 and epoch-1==max(liveRates[8],1)*integer(floor((epoch-1)/max(liveRates[8],1))) then 16 else 0),
        sqrt(reportedPdop^2+reportedTdop^2),
        reportedTdop,
        sqrt(reportedPdop^2-reportedHdop^2),
        reportedHdop,
        reportedHdop/sqrt(2),
        reportedHdop/sqrt(2),
        gpsWeek+noEvent(floor(floor(1000*time+0.5)/604800000)),
        leapSeconds,
        0,
        50,
        7};
    end if;
    nextAcquisition:=(periodMs*(noEvent(floor((1000*time-gridOffset)/periodMs+1e-6))+1)+gridOffset)/1000;
  end when;
end M9N;
