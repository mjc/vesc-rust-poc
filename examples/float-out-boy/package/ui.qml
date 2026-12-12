import Qt.labs.settings 1.0
import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import QtQuick.Dialogs 1.3 as Dl
import QtQuick.Window 2.2
import QtGraphicalEffects 1.15
import Vedder.vesc.vescinterface 1.0
import Vedder.vesc.codeloader 1.0
import Vedder.vesc.commands 1.0
import Vedder.vesc.configparams 1.0
import Vedder.vesc.utility 1.0
import QtQuick.Controls.Material 2.2
Item{id:mainItem
readonly property var trailSafetyOverrideKeys:["tiltback_return_speed","tiltback_duty","tiltback_duty_angle","tiltback_duty_speed","is_dutybeep_enabled","tiltback_hv_angle","tiltback_hv_speed","tiltback_lv_angle","tiltback_lv_speed","persistent_fatal_error","disabled","fault_adc1","fault_adc2","tiltback_hv","tiltback_lv","tiltback_speed"]
property string tabTitle:"Float Out Boy"
property Commands vescCommands:VescIf.commands()
function round(num){if(num!=num){return"--";}
return Math.round(num);}
function toFixed1Zero(num){if(num!=num){return"-.-";}
return num.toFixed(1).replace("-0.0","0.0");}
function toFixed2Zero(num){if(num!=num){return"-.--";}
return num.toFixed(2).replace("-0.00","0.00");}
function fmtFix(val,dec,valid){if(valid===false||typeof val!=="number"||!Number.isFinite(val)){return"--";}
return val.toFixed(dec).replace(/^-0(\.0+)?$/,"0$1");}
function clamp(val,min,max){if(val>max){return max;}
if(val<min){return min;}
return val;}
function parseVersion(ver){var dotSplit=ver.split(".");if(dotSplit.length<3){return[0,0,0,""];}
var lastPart=dotSplit[2];var dashPos=lastPart.search("-");var patch=lastPart;var suffix="";if(dashPos>0){patch=lastPart.substring(0,dashPos);suffix=lastPart.substring(dashPos+1);}
return[Number(dotSplit[0]),Number(dotSplit[1]),Number(patch),suffix];}
function versionMajorMinor(ver){if(typeof ver!=="string"){return[0,0];}
var arr=ver.split(".");if(arr.length<2||!/^\d+$/.test(arr[0])||!/^\d+$/.test(arr[1])){return[0,0];}
var major=Number(arr[0]);var minor=Number(arr[1]);return Number.isSafeInteger(major)&&Number.isSafeInteger(minor)?[major,minor]:[0,0];}
function cmpVersion(a,b){for(var i=0;i<3;i++){if(a[i]<b[i]){return-1;}else if(a[i]>b[i]){return 1;}}
return 0;}
Timer{id:packageConnectionWatchdog
interval:5000
running:true
onTriggered:{state.pkgState=state.s_Disconnected;state.trailConfigPending=false;state.trailConfigWritePending=false;state.trailConfigWriteSentMs=0;state.resetTrailConfigState();state.trailConfigCrc32=0;state.trailConfigFlagsExtra=0;state.trailSessionInfo=null;state.trailSessionReqMs=0;state.trailRlsValid=false;state.trailRlsKaEst=0;state.trailLearnedMassKg=0;state.trailConfigWriteStatus="Disconnected";}}
Timer{running:state.trailConfigWritePending
repeat:true
interval:200
onTriggered:{state.expirePendingTrailWrite();}}
Timer{running:true
repeat:true
interval:100
onTriggered:{vescCommands.getValuesSetup();if(state.commsState===state.comms_Info){commands.sendGetInfo();}else if(state.commsState===state.comms_RTDataIDs){commands.sendGetRtDataIds();}else{commands.sendGetRtData();}}}
Timer{running:lights.enabled
repeat:true
interval:250
triggeredOnStart:true
onTriggered:{commands.sendLightsControl();}}
Timer{id:trailPollTimer
property int contactTick:0
running:state.commsState===state.comms_Initialized
repeat:true
interval:100
triggeredOnStart:true
onTriggered:{state.refreshTrailSampleAge();state.expirePendingTrailWrite();commands.sendTrailTelemetry();if(bottomStackTabs.currentIndex===2){commands.sendTrailContactTelemetry();}else{contactTick=(contactTick+1)%2;if(contactTick===0){commands.sendTrailContactTelemetry();}}if(!state.trailConfigLoaded){commands.sendGetTrailConfig();}else if((!state.trailSessionInfo||state.trailSessionInfo.configCrc32!==state.trailConfigCrc32)&&(Date.now()-state.trailSessionReqMs)>=1000){state.trailSessionReqMs=Date.now();commands.sendGetTrailSessionInfo();}}}
QtObject{id:board
function getId(){return VescIf.getLastBleAddr();}
function getName(){var name=VescIf.getBleName(VescIf.getLastBleAddr());if(!name){return null;}
return name;}
function setName(name){VescIf.storeBleName(VescIf.getLastBleAddr(),name);VescIf.storeSettings();}
function getFwVersion(){var params=VescIf.getLastFwRxParams();return[params.major,params.minor];}}
Connections{id:vescConfig
target:VescIf
property bool useImperial:VescIf.useImperialUnits()
property string distanceUnit:useImperial?"mi":"km"
property string speedUnit:useImperial?"mph":"km/h"
property real imperialFactor:useImperial?0.621371192:1.0;function onUseImperialUnitsChanged(useImperialUnits){useImperial=useImperialUnits;}}
Connections{id:vescConnection
 target:VescIf
 function onPortConnectedChanged(){state.resetTrailConfigState();if(VescIf.isPortConnected()){commands.sendGetTrailConfig();commands.sendTrailTelemetry();}}
 function onUnintentionalBleDisconnect(){state.resetTrailConfigState();}}
Connections{id:motorConfig
property ConfigParams mcConfig:VescIf.mcConfig()
target:mcConfig
property int batteryCells:mcConfig.getParamInt("si_battery_cells")
property real tempMotorStart:mcConfig.getParamDouble("l_temp_motor_start")
property real tempFetStart:mcConfig.getParamDouble("l_temp_fet_start")
property real currentMin:mcConfig.getParamDouble("l_current_min")
property real currentMax:mcConfig.getParamDouble("l_current_max")
property real inCurrentMin:mcConfig.getParamDouble("l_in_current_min")
property real inCurrentMax:mcConfig.getParamDouble("l_in_current_max")
function onParamChangedDouble(src,name,newParam){if(name==="foc_motor_flux_linkage"){state.invalidateTrailSessionInfo();}else if(name==="si_wheel_diameter"||name==="si_gear_ratio"){state.invalidateTrailSessionInfo();}else if(name==="l_temp_motor_start"){tempMotorStart=newParam;}else if(name==="l_temp_fet_start"){tempFetStart=newParam;}else if(name==="l_current_min"){currentMin=newParam;}else if(name==="l_current_max"){currentMax=newParam;}else if(name==="l_in_current_min"){inCurrentMin=newParam;}else if(name==="l_in_current_max"){inCurrentMax=newParam;}}
function onParamChangedInt(src,name,newParam){if(name==="si_battery_cells"){batteryCells=newParam;}else if(name==="si_motor_poles"){state.invalidateTrailSessionInfo();}}}
Connections{id:packageConfig
target:VescIf
property ConfigParams pkgConfig:VescIf.customConfig(0);property bool updateDue:false
signal update
property Connections pkgConns:Connections{target:packageConfig.pkgConfig
function onParamChangedDouble(src,name,newParam){packageConfig.pendingUpdate();}
function onParamChangedInt(src,name,newParam){packageConfig.pendingUpdate();}
function onParamChangedEnum(src,name,newParam){packageConfig.pendingUpdate();}
function onParamChangedQString(src,name,newParam){packageConfig.pendingUpdate();}
function onParamChangedBool(src,name,newParam){packageConfig.pendingUpdate();}}
property Timer updateTimer:Timer{id:updateTimer
interval:100
onTriggered:{packageConfig.fireDueUpdate();}}
property Timer dueTimer:Timer{id:dueTimer
interval:2000
onTriggered:{packageConfig.fireDueUpdate();}}
function pendingUpdate(){updateTimer.restart();}
function armDueUpdate(){updateDue=true;dueTimer.restart();}
function disarmDueUpdate(){updateDue=false;dueTimer.stop();}
function fireDueUpdate(){if(updateDue){updateDue=false;update();}}
function onCustomConfigLoadDone(){pkgConfig=VescIf.customConfig(0);if(isDefault()){armDueUpdate();}else{update();}}
function configWritten(){disarmDueUpdate();unsetDefault();update();}
function checkConfig(){state.configLoadingError=!pkgConfig;return!!pkgConfig;}
function writeConfig(){if(!checkConfig())return;unsetDefault();vescCommands.customConfigSet(0,pkgConfig);update();}
function isDefault(){if(!checkConfig())return null;return pkgConfig.getParamBool("meta.is_default");}
function unsetDefault(){if(!checkConfig())return;pkgConfig.updateParamBool("meta.is_default",false);}
function setDisabled(disabled){if(!checkConfig())return;pkgConfig.updateParamBool("disabled",disabled);writeConfig();}
function getParamValue(name){if(pkgConfig.isParamDouble(name)){return pkgConfig.getParamDouble(name);}else if(pkgConfig.isParamInt(name)){return pkgConfig.getParamInt(name);}else if(pkgConfig.isParamEnum(name)){return pkgConfig.getParamEnum(name);}else if(pkgConfig.isParamBool(name)){return pkgConfig.getParamBool(name);}else if(pkgConfig.isParamQString(name)){return pkgConfig.getParamQString(name);}else if(pkgConfig.isParamBitfield(name)){return pkgConfig.getParamInt(name);}
return null;}
function getParamType(name){if(pkgConfig.isParamDouble(name)){return"Double";}else if(pkgConfig.isParamInt(name)){return"Int";}else if(pkgConfig.isParamEnum(name)){return"Enum";}else if(pkgConfig.isParamBool(name)){return"Bool";}else if(pkgConfig.isParamQString(name)){return"String";}else if(pkgConfig.isParamBitfield(name)){return"Bitfield";}
return null;}
function getDisplayName(name){return pkgConfig.getLongName(name);}
function getEnumNames(name){return pkgConfig.getParamEnumNames(name);}
function paramIsTune(name){var tuneBlacklist=["hertz","inputtilt_remote_type","inputtilt_deadband","is_footbeep_enabled","is_beeper_enabled"];return!name.startsWith("haptic.")&&!name.startsWith("hardware.")&&!name.startsWith("bms.")&&!tuneBlacklist.includes(name)&&!mainItem.trailSafetyOverrideKeys.includes(name);}
function fetchConfig(){if(!checkConfig())return null;var settings={};for(let subGroup of pkgConfig.getParamSubgroups("General")){for(let param of pkgConfig.getParamsFromSubgroup("General",subGroup)){var value=getParamValue(param);if(value!==null){settings[param]=value;}}}
return settings;}
function isTuneConfig(config){if(!config||!config.settings||typeof config.settings!=="object"||Array.isArray(config.settings)||config.name==="Full Backup"){return false;}
var keys=Object.keys(config.settings);if(keys.length===0){return false;}
for(var i=0;i<keys.length;i++){if(!keys[i]||(!paramIsTune(keys[i])&&!mainItem.trailSafetyOverrideKeys.includes(keys[i]))){return false;}}
return true;}
function versionCompatible(config){if(!config.package||config.package.name!==tuneManager.packageName){VescIf.emitStatusMessage("Error: Backup belongs to another package",false);return false;}
var[major,minor]=versionMajorMinor(config.version);if(major!==tuneManager.formatVersionMajor||minor>tuneManager.formatVersionMinor){VescIf.emitStatusMessage("Error: Incompatible version: %1".arg(config.version),false);return false;}
return true;}
function isParamValueValid(name,value){if(!pkgConfig){return false;}var type=getParamType(name);if(type==="Double"){return typeof value==="number"&&Number.isFinite(value);}if(type==="Int"||type==="Bitfield"){return typeof value==="number"&&Number.isFinite(value)&&Number.isInteger(value);}if(type==="Enum"){var enumNames=getEnumNames(name);return typeof value==="number"&&Number.isFinite(value)&&Number.isInteger(value)&&value>=0&&value<enumNames.length;}if(type==="Bool"){return typeof value==="boolean";}if(type==="String"){return typeof value==="string";}return false;}
function configValidationErrors(config){if(!pkgConfig||!config||!config.settings||typeof config.settings!=="object"||Array.isArray(config.settings)){return["settings"];}var invalid=[];var keys=Object.keys(config.settings);for(var i=0;i<keys.length;i++){if(getParamType(keys[i])!==null&&!isParamValueValid(keys[i],config.settings[keys[i]])){invalid.push(keys[i]);}}return invalid;}
function clampParam(name,value){if(pkgConfig.isParamDouble(name)){return Math.min(Math.max(value,pkgConfig.getParamMinDouble(name)),pkgConfig.getParamMaxDouble(name));}else if(pkgConfig.isParamInt(name)){return Math.min(Math.max(value,pkgConfig.getParamMinInt(name)),pkgConfig.getParamMaxInt(name));}
return value;}
function setParamValue(name,value){if(getParamType(name)===null){return true;}if(!isParamValueValid(name,value)){return false;}value=clampParam(name,value);if(pkgConfig.isParamDouble(name)){pkgConfig.updateParamDouble(name,value);}else if(pkgConfig.isParamInt(name)){pkgConfig.updateParamInt(name,value);}else if(pkgConfig.isParamBool(name)){pkgConfig.updateParamBool(name,value);}else if(pkgConfig.isParamEnum(name)){pkgConfig.updateParamEnum(name,value);}else if(pkgConfig.isParamQString(name)){pkgConfig.updateParamString(name,value);}else if(pkgConfig.isParamBitfield(name)){pkgConfig.updateParamInt(name,value);}return true;}
function applyConfig(config){if(!checkConfig())return;if(!versionCompatible(config)){return;}
var invalid=configValidationErrors(config);if(invalid.length>0){VescIf.emitStatusMessage("Configuration contains invalid values: "+invalid.join(", "),false);return;}
if(tuneManager.trailFeelApplyBlocked(config)){VescIf.emitStatusMessage("Blocked under Trail Feel: tune changes Trail Feel-sensitive settings.",false);return;}
for(let[key,value]of Object.entries(config.settings)){if(!setParamValue(key,value)){return;}}
writeConfig();}
function diffConfig(other){var differs=[];var otherMissing=[];var otherSettings={};if(other&&other.settings&&typeof other.settings==="object"&&!Array.isArray(other.settings)){otherSettings=Object.assign({},other.settings);if(VescIf.customConfigsLoaded()){for(let subGroup of pkgConfig.getParamSubgroups("General")){for(let paramName of pkgConfig.getParamsFromSubgroup("General",subGroup)){var value=getParamValue(paramName);if(value===null){continue;}
if(otherSettings.hasOwnProperty(paramName)){var candidate=otherSettings[paramName];if(!isParamValueValid(paramName,candidate)){differs.push({"name":paramName,"value":value,"otherValue":candidate});}else{var otherValue=clampParam(paramName,candidate);if(value!==otherValue){differs.push({"name":paramName,"value":value,"otherValue":otherValue});}}
delete otherSettings[paramName];}else{otherMissing.push(paramName);}}}}}
return{"differs":differs,"missing":Object.values(otherSettings),"otherMissing":otherMissing,}}}
Connections{id:commands
target:vescCommands
readonly property int c_INFO:0
readonly property int c_HANDTEST:13
readonly property int c_REMOTE:15
readonly property int c_LIGHTS_CONTROL:20
readonly property int c_FLYWHEEL:22
readonly property int c_REALTIME_DATA_INTERNAL:31
readonly property int c_REALTIME_DATA_INTERNAL_IDS:32
readonly property int c_ALERTS_LIST:35
readonly property int c_ALERTS_CONTROL:36
readonly property int c_GET_TRAIL_CONFIG:44
readonly property int c_SET_TRAIL_CONFIG:45
readonly property int c_TRAIL_SESSION_INFO:46
readonly property int c_TRAIL_TELEMETRY:47
readonly property int c_TRAIL_CONTACT_TELEMETRY:48
function getFloat16(dataView,ind){var x=dataView.getUint16(ind);var e=(x&0x7C00)>>10;var m16=x&0x03FF;var m=m16<<13;var v=m16>0?140+Math.floor(Math.log2(m16)):0;var r=(x&0x8000)<<16|(e!=0)*((e+112)<<23|m)|((e==0)&(m!=0))*((v-37)<<23|((m<<(150-v))&0x007FE000));return new Float32Array(new Uint32Array([r]).buffer)[0];}
function getString(dataView,ind){var str="";var size=dataView.getUint8(ind++);for(var j=0;j<size;j++){str+=String.fromCharCode(dataView.getUint8(ind++));}
return[str,ind];}
function getStrings(dataView,ind){var num=dataView.getUint8(ind++);var strs=[];for(var i=0;i<num;i++){var str;[str,ind]=getString(dataView,ind);strs.push(str);}
return[strs,ind];}
function createData(size,command){var data=new DataView(new ArrayBuffer(size));var ind=0;data.setUint8(ind++,101);data.setUint8(ind++,command);return data;}
function sendGetInfo(){var data=createData(4,c_INFO);data.setUint8(2,2);vescCommands.sendCustomAppData(data.buffer);}
function sendGetRtData(){vescCommands.sendCustomAppData(createData(2,c_REALTIME_DATA_INTERNAL).buffer);}
function sendGetRtDataIds(){vescCommands.sendCustomAppData(createData(2,c_REALTIME_DATA_INTERNAL_IDS).buffer);}
function sendLightsControl(on,headlightsOn){var data=createData(7,c_LIGHTS_CONTROL);var mask=0;var value=0;if(on!==undefined){mask|=0b01;if(on){value|=0b01;}}
if(headlightsOn!==undefined){mask|=0b10;if(headlightsOn){value|=0b10;}}
data.setUint32(2,mask);data.setUint8(6,value);vescCommands.sendCustomAppData(data.buffer);}
function sendAlertsList(startTime){var data=createData(6,c_ALERTS_LIST);if(startTime!==undefined&&startTime!==null){data.setUint32(2,startTime);}
vescCommands.sendCustomAppData(data.buffer);}
function sendAlertsClearFatal(){var data=createData(3,c_ALERTS_CONTROL);data.setUint8(2,0x1);vescCommands.sendCustomAppData(data.buffer);}
function sendRemote(value){var data=createData(3,c_REMOTE);data.setUint8(2,value*127);vescCommands.sendCustomAppData(data.buffer);}
function sendHandtest(on){var data=createData(3,c_HANDTEST);data.setUint8(2,on);vescCommands.sendCustomAppData(data.buffer);}
function sendFlywheel(on){var data=createData(9,c_FLYWHEEL);data.setUint8(2,on?130:128);if(on){data.setUint8(3,0);data.setUint8(4,0);data.setUint8(5,0);data.setUint8(6,0);data.setUint8(7,1);data.setUint8(8,0);}
vescCommands.sendCustomAppData(data.buffer);}
function trailCrc32(bytes,len){var crc=0xFFFFFFFF;for(var i=0;i<len;i++){crc^=bytes[i];for(var b=0;b<8;b++){crc=(crc&1)?((crc>>>1)^0xEDB88320):(crc>>>1);}}
return(~crc)>>>0;}
function sendGetTrailConfig(){vescCommands.sendCustomAppData(createData(2,c_GET_TRAIL_CONFIG).buffer);}
function sendGetTrailSessionInfo(){vescCommands.sendCustomAppData(createData(2,c_TRAIL_SESSION_INFO).buffer);}
function sendTrailTelemetry(){vescCommands.sendCustomAppData(createData(2,c_TRAIL_TELEMETRY).buffer);}
function sendTrailContactTelemetry(){vescCommands.sendCustomAppData(createData(2,c_TRAIL_CONTACT_TELEMETRY).buffer);}
function sendSetTrailConfig(cfg,persistToEeprom){if(!state.trailConfigLoaded||!state.trailConfigRaw||state.trailConfigRaw.length!==184){state.trailConfigWriteStatus="Loading config first";sendGetTrailConfig();return;}
if(state.trailConfigWritePending){state.trailConfigWriteStatus="Write already pending";return;}
var persist=!!persistToEeprom;
var buf=new ArrayBuffer(187);var out=new Uint8Array(buf);out[0]=101;out[1]=c_SET_TRAIL_CONFIG;out.set(state.trailConfigRaw,2);var dv=new DataView(buf,2,184);dv.setUint8(6,2);var flags=(cfg.gainsEnable?0x02:0)|(cfg.spinupCap?0x04:0)|(cfg.airborneCap?0x08:0)|(cfg.earlyHv?0x10:0)|(cfg.aidedAhrs?0x20:0)|(cfg.slipTc?0x40:0)|(cfg.autoCalibrateKa?0x80:0);dv.setUint8(7,flags);dv.setFloat32(16,clamp(cfg.massKg,20.0,250.0),true);dv.setFloat32(32,clamp(cfg.observerTauS,0.01,2.0),true);dv.setFloat32(36,clamp(cfg.loadGainUp,0.0,10.0),true);dv.setFloat32(40,clamp(cfg.loadVelocityDamping,0.0,5.0),true);dv.setFloat32(44,clamp(cfg.loadDeadband,0.0,5.0),true);dv.setFloat32(48,clamp(cfg.thetaMaxUpDeg,0.0,15.0),true);dv.setFloat32(52,clamp(cfg.thetaLoadRate,0.1,100.0),true);dv.setFloat32(56,clamp(cfg.thetaLoadReleaseRate,0.1,100.0),true);dv.setFloat32(60,clamp(cfg.minSpeedMS,0.0,5.0),true);var ffLoad=clamp(cfg.ffLoadGain,0.0,0.55);var ffHit=clamp(cfg.ffHitGain,0.0,Math.max(0.0,0.55-ffLoad));dv.setFloat32(64,ffLoad,true);dv.setFloat32(68,ffHit,true);dv.setFloat32(72,clamp(cfg.ffSlewAPerS,10.0,2000.0),true);dv.setFloat32(80,clamp(cfg.hvMarginV,0.0,10.0),true);dv.setFloat32(84,clamp(cfg.thetaBrakeMaxDeg,0.0,5.0),true);dv.setFloat32(88,clamp(cfg.brakeIDeadbandA,0.0,20.0),true);dv.setFloat32(92,clamp(cfg.brakeIRefA,5.0,150.0),true);dv.setFloat32(96,clamp(cfg.brakeKDescent,0.0,5.0),true);dv.setFloat32(100,clamp(cfg.brakeDescentFloor,0.0,1.0),true);dv.setFloat32(104,clamp(cfg.turnKDegPerG,0.0,15.0),true);dv.setFloat32(108,clamp(cfg.turnCMaxG,0.1,2.0),true);dv.setFloat32(112,clamp(cfg.turnAttenUp,0.0,1.0),true);dv.setFloat32(116,clamp(cfg.turnAttenDown,0.0,1.0),true);dv.setFloat32(120,clamp(cfg.turnFfDerateGain,0.0,1.5),true);dv.setFloat32(124,clamp(cfg.gainSchedDeltaP,0.0,0.5),true);dv.setFloat32(128,clamp(cfg.gainSchedDeltaR,0.0,0.5),true);dv.setFloat32(132,clamp(cfg.gainSchedDeltaI,0.0,0.5),true);dv.setFloat32(136,clamp(cfg.gainSchedTauS,0.02,2.0),true);dv.setFloat32(140,clamp(cfg.antiWindupGain,0.0,30.0),true);dv.setFloat32(144,clamp(cfg.aidedAhrsStrength,0.0,1.0),true);dv.setFloat32(148,clamp(cfg.slipTcThreshold,0.3,4.0),true);dv.setFloat32(152,clamp(cfg.slipTcDerate,0.0,0.8),true);dv.setFloat32(156,clamp(cfg.loadGainDown,0.0,10.0),true);dv.setFloat32(160,clamp(cfg.loadBumpGain,0.0,6.0),true);dv.setFloat32(164,clamp(cfg.thetaMaxDownDeg,0.0,15.0),true);dv.setFloat32(168,clamp(cfg.thetaLoadReversalBoost,1.0,4.0),true);dv.setFloat32(172,clamp(cfg.loadSpeedBoost,-0.5,1.0),true);dv.setFloat32(176,clamp(cfg.loadSteepRamp,0.0,1.0),true);var crc=trailCrc32(out.subarray(2,182),180);dv.setUint32(180,crc,true);out[186]=persist?1:0;state.trailTelemetryValid=false;state.trailConfigPending=true;state.trailConfigWritePending=true;state.trailConfigWriteSentMs=Date.now();state.trailExpectedWriteCrc=crc>>>0;state.trailPendingWriteCount=state.trailPendingWriteCount+1;state.trailConfigWriteStatus=persist?"Saving...":"Applying...";vescCommands.sendCustomAppData(buf);}
function onValuesSetupReceived(values,mask){batteryBar.value=values.battery_level*100;odometer.value=values.odometer*0.001*vescConfig.imperialFactor;tachometer.value=values.tachometer_abs*0.001*vescConfig.imperialFactor;var speed=Math.abs(values.speed*3.6*vescConfig.imperialFactor);consumption.add(Math.max(Math.min(values.current_in*values.v_in/Math.max(speed,1e-6),60),-60));}
function onCustomAppDataReceived(data){if(data.byteLength<2){return;}var dv=new DataView(data,0);var ind=0;var packageId=dv.getUint8(ind++);if(packageId!==101){return;}
var msgtype=dv.getUint8(ind++);if(msgtype==c_INFO){ind+=1;var flags=dv.getUint8(ind++);ind+=47;state.ticksPerSecond=dv.getUint32(ind);ind+=4;var capabilities=dv.getUint32(ind);ind+=4;state.setCapabilities(capabilities);var extraFlags=dv.getUint8(ind++);state.commsState=state.comms_RTDataIDs;}else if(msgtype==c_LIGHTS_CONTROL){var values=dv.getUint8(ind++);lights.on=values&0b01;lights.headlightsOn=values&0b10;}else if(msgtype===c_ALERTS_LIST){alerts.receiveAlertsList(dv,ind);}else if(msgtype===c_REALTIME_DATA_INTERNAL){if(state.commsState!==state.comms_Initialized){return;}
var mask=dv.getUint8(ind++);var hasRuntime=!!(mask&0x1);var hasCharging=!!(mask&0x2);var hasAlerts=!!(mask&0x4);ind++;var time=dv.getUint32(ind);ind+=4;state.setTimeReference(time);var stateFlags=dv.getUint32(ind);ind+=4;state.pkgMode=(stateFlags>>28)&0b11;state.pkgState=(stateFlags>>24)&0b11;var fpState=(stateFlags>>22)&0b11;state.fpState=fpState;var flags=(stateFlags>>16)&0b111111;var wheelslip=flags&0b000001;state.wheelslip=wheelslip;state.darkride=flags&0b000010;state.charging=flags&0b100000;state.fatalError=flags&0b010000;var sat=(stateFlags>>12)&0xF;state.setpointAdjustmentType=sat;state.stopCondition=(stateFlags>>8)&0xF;state.beepReason=stateFlags&0xFF;var rtDataIdleIts=state.rtDataIdleItems;var rtDataAllIts=state.rtDataAllItems;var newRt=Array(rtDataAllIts.length).fill(NaN);var i=0;for(;i<rtDataIdleIts.length;i++){newRt[i]=getFloat16(dv,ind);ind+=2;}
if(hasRuntime){for(;i<rtDataAllIts.length;i++){newRt[i]=getFloat16(dv,ind);ind+=2;}}
state.rtData=state.newRtData(newRt);if(hasCharging){chargingInfo.current=getFloat16(dv,ind);ind+=2;chargingInfo.voltage=getFloat16(dv,ind);ind+=2;}
if(hasAlerts){ind+=9;}}else if(msgtype===c_REALTIME_DATA_INTERNAL_IDS){if(state.commsState!==state.comms_RTDataIDs){return;}
[state.rtDataIdleItems,ind]=getStrings(dv,ind);[state.rtDataRuntimeItems,ind]=getStrings(dv,ind);state.rtDataAllItems=state.rtDataIdleItems.concat(state.rtDataRuntimeItems);state.commsState=state.comms_Initialized;}else if(msgtype===c_GET_TRAIL_CONFIG){if(dv.byteLength<186){return;}
state.receiveTrailConfig(dv,ind,0);}else if(msgtype===c_SET_TRAIL_CONFIG){if(dv.byteLength<187){return;}
var ack=dv.getUint8(ind++);state.receiveTrailConfig(dv,ind,ack);}else if(msgtype===c_TRAIL_SESSION_INFO){if(dv.byteLength<38){return;}
state.receiveTrailSessionInfo(dv);}else if(msgtype===c_TRAIL_TELEMETRY){if(dv.byteLength<188){return;}
state.receiveTrailTelemetry(dv,ind);}else if(msgtype===c_TRAIL_CONTACT_TELEMETRY){if(dv.byteLength<72){return;}
state.receiveTrailContactTelemetry(dv);}
packageConnectionWatchdog.restart();}}
Settings{id:preferences
category:"fob_preferences"
property int speedDialMax:vescConfig.useImperial?30:40
property alias showBattVoltage:prefShowBattVoltage.checked
property alias showBattVoltagePerCell:prefShowBattVoltagePerCell.checked
property alias battCurrentLog:prefBattCurrentLog.checked
property int tempWarningOffset:10
property alias showWelcomeDialog:prefShowWelcomeDialog.checked
property alias checkForNewVersions:prefCheckForNewVersions.checked
property int speedSubMode:0
property bool hudShowLoadBar:false}
Settings{id:persistentData
category:"fob_persistentData"
property var lastPackageUpdateCheck
property var packageUpdateSnooze
property string trailUploadUrl:"https://rides.cutout.lol/v1/telemetry-csv"
property string trailUploadToken:""}
QtObject{id:updateChecker
property CodeLoader packageLoader:CodeLoader{id:packageLoader
function getPackageVersion(pkgName){var pkgs=reloadPackageArchive();for(var pkg of pkgs){if(!pkg.isLibrary&&shouldShowPackage(pkg)&&pkg.name===pkgName){var li=pkg.description.match(/<li>Version: [a-zA-Z0-9._-]+<\/li>/g);if(li){var version=li[0];return version.substring(13,version.length-5);}
var md_bullet=pkg.description.match(/\n- Version: [a-zA-Z0-9._-]+\n/g);if(md_bullet){var version=md_bullet[0];return version.substring(11,version.length);}}}
return null;}
Component.onCompleted:{setVesc(VescIf)}}
function check(){if(!preferences.checkForNewVersions){return;}
var pkgName="Float Out Boy";var pkgVersion="0.1.0";if(pkgName.includes("PACKAGE_NAME")){return;}
var now=Date.now();var oneDayMs=24*60*60*1000;var lpuc=persistentData.lastPackageUpdateCheck;if(!lpuc||now-lpuc>oneDayMs){packageLoader.downloadPackageArchive();persistentData.lastPackageUpdateCheck=Date.now();}
var pus=persistentData.packageUpdateSnooze;if(pus&&now-pus<30*oneDayMs){return;}
var version=packageLoader.getPackageVersion(pkgName);if(!version){print("Float Out Boy: Failed to retrieve package version");return;}
if(cmpVersion(parseVersion(version),parseVersion(pkgVersion))==1){newPackageVersionDialog.show(version);}}}
component UIHint:Item{id:hint
visible:SwipeView.view?(SwipeView.isCurrentItem||SwipeView.isPreviousItem||SwipeView.isNextItem):false
x:SwipeView.view?SwipeView.index*SwipeView.view.width:0
property var target
property real targetX
property real targetY
property real targetWidth
property real targetHeight
property Settings settings
property string hintId
property bool shown
function updateTarget(){if(target!==null){var ref=SwipeView.view||hint;var p=ref.mapFromItem(target,0,0);targetX=p.x;targetY=p.y;}}
onTargetChanged:{targetWidth=target.width;targetHeight=target.height;updateTarget();}
Connections{target:hint.target
function onXChanged(){hint.updateTarget();}
function onYChanged(){hint.updateTarget();}
function onWidthChanged(){hint.targetWidth=target.width;hint.updateTarget();}
function onHeightChanged(){hint.targetHeight=target.height;hint.updateTarget();}}
Component.onCompleted:{shown=settings[hintId];}
onShownChanged:{settings[hintId]=shown;}
MouseArea{z:10
anchors.fill:parent}}
component UIHintText:NText{anchors.margins:50
width:parent.width-50
font.pointSize:15
horizontalAlignment:TextInput.AlignHCenter
wrapMode:Text.WordWrap}
component UIHintFrame:Item{anchors.fill:parent
anchors.margins:-3
Rectangle{id:uiHintRect
anchors.fill:parent
color:"transparent"
border.color:Utility.getAppHexColor("lightAccent")
border.width:2
radius:8
opacity:0.7}
Glow{anchors.fill:uiHintRect
radius:4
samples:radius*8+1
opacity:0.4
color:Utility.getAppHexColor("lightAccent")
source:uiHintRect
spread:0.9}}
property var gState:state
Component{id:statusTextComp
UIHint{target:statusText
StatusText{id:statusTextSubject
x:parent.targetX
y:parent.targetY
width:parent.targetWidth
height:parent.targetHeight
globState:gState
UIHintFrame{}}
UIHintText{anchors.horizontalCenter:statusTextSubject.horizontalCenter
anchors.bottom:statusTextSubject.top
text:"Tap the state text to show more board state details like Stop Condition, Last Beep Reason, errors and faults."}}}
QtObject{id:uiHints
property Settings uiHintsSettings:Settings{id:uiHintsSettings
category:"fob_uiHints"
property bool statusText}
readonly property var hints:new Map([["statusText",statusTextComp],])
function fill(container){for(let[key,value]of hints){if(!uiHintsSettings[key]){value.createObject(container,{settings:uiHintsSettings,hintId:key});}}}
function reset(){for(let key of hints.keys()){uiHintsSettings[key]=false;}}}
Connections{id:tuneManager
target:packageConfig
readonly property int formatVersionMajor:1
readonly property int formatVersionMinor:0
readonly property string formatVersion:"%1.%2".arg(formatVersionMajor).arg(formatVersionMinor)
readonly property string packageName:"Float Out Boy"
readonly property string packageVersion:"1.3.0"
signal idBackupFinished(var backup)
signal autoBackupFinished(var backup)
property int defaultTuneDiffCount:0
property var tuneStorage:Settings{id:tuneStorage
category:"fob_configs"
property var fullBackup}
function updatePackageDataInTune(tune){tune.package={"name":packageName,"version":packageVersion};}
function refreshDefaultTuneDiff(){defaultTuneDiffCount=VescIf.customConfigsLoaded()?packageConfig.diffConfig(defaultTuneConfig()).differs.length:0;}
function defaultTuneConfig(){return{"version":formatVersion,"name":"Default Tune","description":"Default Float Out Boy package tune","package":{"name":packageName,"version":packageVersion},"settings":Object.assign({},defaultTuneSettings)};}
function onUpdate(){triggerAutoRestore();refreshDefaultTuneDiff();}
property alias fullBackup:tuneStorage.fullBackup
function createBackup(){var config=packageConfig.fetchConfig();if(!config){return null;}
var backup={"version":formatVersion,"name":"Full Backup","date":new Date(),"board":{"id":board.getId()},"settings":config};updatePackageDataInTune(backup);var boardName=board.getName();if(boardName){backup.board.name=boardName;}
return backup;}
function loadBackup(name){var backup=tuneStorage.value(name);if(!backup||typeof backup!=="object"||!backup.package||backup.package.name!==packageName||!backup.settings||typeof backup.settings!=="object"||Array.isArray(backup.settings)){return null;}
return backup;}
function saveBackup(name,backup){tuneStorage.setValue(name,backup);}
function globalBackup(){var backup=createBackup();if(!backup){return;}
fullBackup=backup;}
function globalRestore(){var backup=loadBackup("fullBackup");if(!backup){return;}
applyConfigDialog.show(backup,false,false);}
function idBackup(){var backup=createBackup();if(!backup){return;}
saveBackup("backup_"+board.getId(),backup);idBackupFinished(backup);}
function idRestore(){var backup=loadBackup("backup_"+board.getId());if(!backup){return;}
applyConfigDialog.show(backup,false,false);}
function autoBackup(){var backup=createBackup();if(!backup){return;}
saveBackup("auto_backup_"+board.getId(),backup);autoBackupFinished(backup);}
function autoRestore(){var backup=loadBackup("auto_backup_"+board.getId());if(!backup){return;}
applyConfigDialog.show(backup,false,false);}
function triggerAutoRestore(){if(!packageConfig.checkConfig()){return;}
if(packageConfig.isDefault()){var backup=loadBackup("auto_backup_"+board.getId());if(!backup){print("Float Out Boy: No automatic backup to restore.");}else if(packageConfig.diffConfig(backup).differs.length===0){print("Float Out Boy: Automatic backup matches defaults, skipping.");}else{print("Float Out Boy: Automatic backup restore.");applyConfigDialog.show(backup,true,false);}}else{print("Float Out Boy: Automatic config backup.");autoBackup();}}
readonly property var defaultTuneSettings:({"kp":20,"kp2":0.6,"ki":0.005,"ki_limit":30,"mahony_kp":2,"mahony_kp_roll":1.4,"tiltback_constant":0,"tiltback_constant_erpm":500,"tiltback_variable_max":0,"tiltback_variable":0.3,"tiltback_variable_erpm":0,"noseangling_speed":5})
function mergeTuneWithDefaults(cfg){if(!cfg){return cfg;}var merged={};var defKeys=Object.keys(defaultTuneSettings);for(var i=0;i<defKeys.length;i++){merged[defKeys[i]]=defaultTuneSettings[defKeys[i]];}var raw=cfg.settings||cfg.params||{};if(raw&&typeof raw==="object"&&!Array.isArray(raw)){var rawKeys=Object.keys(raw);for(var j=0;j<rawKeys.length;j++){var k=rawKeys[j];if(defaultTuneSettings.hasOwnProperty(k)||mainItem.trailSafetyOverrideKeys.includes(k)){merged[k]=raw[k];}}}var out=Object.assign({},cfg);out.settings=merged;return out;}
function trailFeelTuneWarnings(cfg,isTune){if(!cfg)return[];var p=cfg.settings||cfg.params||cfg;
if(!p||typeof p!=="object"||Array.isArray(p))return[];var w=[];function numeric(name){if(!p.hasOwnProperty(name))return null;var n=p[name];return typeof n==="number"&&Number.isFinite(n)?n:NaN;}
var kp=numeric("kp"),kp2=numeric("kp2"),ki=numeric("ki");if((kp!==null&&!Number.isFinite(kp))||(kp2!==null&&!Number.isFinite(kp2))||(ki!==null&&!Number.isFinite(ki))){w.push("Invalid numeric tune values");}else if((kp!==null&&kp>30)||(kp2!==null&&kp2>1.0)||(ki!==null&&ki>0.02)){w.push("High PID gains (kp/kp2/ki)");}
var mahonyKp=numeric("mahony_kp"),mahonyRoll=numeric("mahony_kp_roll");if((mahonyKp!==null&&!Number.isFinite(mahonyKp))||(mahonyRoll!==null&&!Number.isFinite(mahonyRoll))||(mahonyKp!==null&&mahonyKp>2.0)||(mahonyRoll!==null&&mahonyRoll>2.0)){w.push("Aggressive Mahony AHRS gains");}
var tiltback=numeric("tiltback_constant");if(tiltback!==null&&(!Number.isFinite(tiltback)||Math.abs(tiltback)>1e-6)){w.push("Non-zero constant tiltback");}
var limits=mainItem.trailSafetyOverrideKeys;for(var j=0;j<limits.length;j++){var name=limits[j];if(!p.hasOwnProperty(name))continue;if(!packageConfig.isParamValueValid(name,p[name])){w.push("Invalid safety override value: "+name);break;}if(isTune){w.push("Safety/fault/voltage/duty limit overrides");break;}var current=packageConfig.getParamValue(name);if(p[name]!==current){w.push("Safety/fault/voltage/duty limit overrides");break;}}
return w;}
function trailFeelApplyBlocked(cfg,isTune){if(isTune===undefined){isTune=packageConfig.isTuneConfig(cfg);}return trailFeelTuneWarnings(cfg,isTune).length>0;}
Component.onCompleted:{var idBackup=loadBackup("backup_"+board.getId());if(idBackup){idBackupFinished(idBackup);}
var autoBackup=loadBackup("auto_backup_"+board.getId());if(autoBackup){autoBackupFinished(autoBackup);}
refreshDefaultTuneDiff();}}
QtObject{id:trailPresets
readonly property var trailRidePresets:[
{"label":"Balanced","subtitle":"Neutral all-around feel","gainsEnable":true,"spinupCap":false,"airborneCap":false,"slipTc":false,"observerTauS":0.12,"loadGainUp":0.8,"loadGainDown":0.8,"loadBumpGain":0.0,"loadVelocityDamping":0.0,"loadDeadband":0.35,"thetaMaxUpDeg":3.0,"thetaMaxDownDeg":3.0,"thetaLoadRate":12.0,"thetaLoadReleaseRate":15.0,"thetaLoadReversalBoost":1.0,"loadSpeedBoost":0.0,"loadSteepRamp":0.0,"minSpeedMS":0.8,"ffLoadGain":0.0,"ffHitGain":0.25,"ffSlewAPerS":250.0,"thetaBrakeMaxDeg":0.5,"brakeIDeadbandA":3.0,"brakeIRefA":30.0,"brakeKDescent":0.4,"brakeDescentFloor":0.25,"turnKDegPerG":4.0,"turnCMaxG":0.8,"turnAttenUp":0.4,"turnAttenDown":0.2,"turnFfDerateGain":0.6,"gainSchedDeltaP":0.25,"gainSchedDeltaR":0.20,"gainSchedDeltaI":0.20,"gainSchedTauS":0.30,"antiWindupGain":4.0,"slipTcThreshold":0.9,"slipTcDerate":0.5},
{"label":"Snowboard","subtitle":"Deep carve & smooth hold","gainsEnable":true,"spinupCap":false,"airborneCap":false,"slipTc":false,"observerTauS":0.12,"loadGainUp":1.5,"loadGainDown":0.7,"loadBumpGain":0.6,"loadVelocityDamping":0.0,"loadDeadband":0.30,"thetaMaxUpDeg":5.5,"thetaMaxDownDeg":3.0,"thetaLoadRate":16.0,"thetaLoadReleaseRate":8.0,"thetaLoadReversalBoost":1.5,"loadSpeedBoost":0.15,"loadSteepRamp":0.20,"minSpeedMS":0.8,"ffLoadGain":0.05,"ffHitGain":0.20,"ffSlewAPerS":250.0,"thetaBrakeMaxDeg":1.8,"brakeIDeadbandA":2.5,"brakeIRefA":25.0,"brakeKDescent":0.45,"brakeDescentFloor":0.25,"turnKDegPerG":6.5,"turnCMaxG":0.9,"turnAttenUp":0.30,"turnAttenDown":0.15,"turnFfDerateGain":0.5,"gainSchedDeltaP":0.12,"gainSchedDeltaR":0.10,"gainSchedDeltaI":0.10,"gainSchedTauS":0.45,"antiWindupGain":4.0,"slipTcThreshold":0.9,"slipTcDerate":0.5},
{"label":"Skateboard","subtitle":"Snappy street & drop caps","gainsEnable":true,"spinupCap":true,"airborneCap":true,"slipTc":false,"observerTauS":0.08,"loadGainUp":1.1,"loadGainDown":0.4,"loadBumpGain":0.7,"loadVelocityDamping":0.0,"loadDeadband":0.20,"thetaMaxUpDeg":4.0,"thetaMaxDownDeg":2.0,"thetaLoadRate":24.0,"thetaLoadReleaseRate":28.0,"thetaLoadReversalBoost":1.8,"loadSpeedBoost":0.0,"loadSteepRamp":0.10,"minSpeedMS":0.8,"ffLoadGain":0.0,"ffHitGain":0.35,"ffSlewAPerS":250.0,"thetaBrakeMaxDeg":0.15,"brakeIDeadbandA":5.0,"brakeIRefA":35.0,"brakeKDescent":0.5,"brakeDescentFloor":0.2,"turnKDegPerG":1.0,"turnCMaxG":0.6,"turnAttenUp":0.5,"turnAttenDown":0.4,"turnFfDerateGain":0.7,"gainSchedDeltaP":0.30,"gainSchedDeltaR":0.25,"gainSchedDeltaI":0.20,"gainSchedTauS":0.20,"antiWindupGain":4.0,"slipTcThreshold":0.9,"slipTcDerate":0.5},
{"label":"Longboard","subtitle":"Fluid speed & carving","gainsEnable":true,"spinupCap":false,"airborneCap":false,"slipTc":false,"observerTauS":0.14,"loadGainUp":1.2,"loadGainDown":0.75,"loadBumpGain":0.35,"loadVelocityDamping":0.0,"loadDeadband":0.40,"thetaMaxUpDeg":4.5,"thetaMaxDownDeg":3.5,"thetaLoadRate":14.0,"thetaLoadReleaseRate":14.0,"thetaLoadReversalBoost":1.4,"loadSpeedBoost":0.35,"loadSteepRamp":0.15,"minSpeedMS":0.8,"ffLoadGain":0.08,"ffHitGain":0.18,"ffSlewAPerS":250.0,"thetaBrakeMaxDeg":0.8,"brakeIDeadbandA":3.5,"brakeIRefA":32.0,"brakeKDescent":0.4,"brakeDescentFloor":0.3,"turnKDegPerG":5.0,"turnCMaxG":0.9,"turnAttenUp":0.35,"turnAttenDown":0.20,"turnFfDerateGain":0.6,"gainSchedDeltaP":0.40,"gainSchedDeltaR":0.35,"gainSchedDeltaI":0.25,"gainSchedTauS":0.25,"antiWindupGain":4.0,"slipTcThreshold":0.9,"slipTcDerate":0.5},
{"label":"Trail","subtitle":"Max climb, bump punch & TC","gainsEnable":true,"spinupCap":true,"airborneCap":true,"slipTc":true,"observerTauS":0.08,"loadGainUp":1.8,"loadGainDown":0.5,"loadBumpGain":0.8,"loadVelocityDamping":0.0,"loadDeadband":0.30,"thetaMaxUpDeg":7.0,"thetaMaxDownDeg":3.5,"thetaLoadRate":26.0,"thetaLoadReleaseRate":14.0,"thetaLoadReversalBoost":2.0,"loadSpeedBoost":0.30,"loadSteepRamp":0.35,"minSpeedMS":0.8,"ffLoadGain":0.18,"ffHitGain":0.32,"ffSlewAPerS":250.0,"thetaBrakeMaxDeg":0.6,"brakeIDeadbandA":3.0,"brakeIRefA":30.0,"brakeKDescent":0.5,"brakeDescentFloor":0.20,"turnKDegPerG":3.5,"turnCMaxG":0.8,"turnAttenUp":0.50,"turnAttenDown":0.25,"turnFfDerateGain":0.8,"gainSchedDeltaP":0.35,"gainSchedDeltaR":0.30,"gainSchedDeltaI":0.25,"gainSchedTauS":0.25,"antiWindupGain":4.0,"slipTcThreshold":0.9,"slipTcDerate":0.5}
]
readonly property var presetBoolKeys:["gainsEnable","spinupCap","airborneCap","slipTc"]
readonly property var presetNumKeys:["observerTauS","loadGainUp","loadGainDown","loadBumpGain","loadVelocityDamping","loadDeadband","thetaMaxUpDeg","thetaMaxDownDeg","thetaLoadRate","thetaLoadReleaseRate","thetaLoadReversalBoost","loadSpeedBoost","loadSteepRamp","minSpeedMS","ffLoadGain","ffHitGain","ffSlewAPerS","thetaBrakeMaxDeg","brakeIDeadbandA","brakeIRefA","brakeKDescent","brakeDescentFloor","turnKDegPerG","turnCMaxG","turnAttenUp","turnAttenDown","turnFfDerateGain","gainSchedDeltaP","gainSchedDeltaR","gainSchedDeltaI","gainSchedTauS","antiWindupGain","slipTcThreshold","slipTcDerate"]
property string livePresetLabel:""
function approxEq(a,b){return Math.abs(a-b)<1e-4;}
function matchesPreset(p,cfg){for(var i=0;i<presetBoolKeys.length;i++){var bk=presetBoolKeys[i];if(cfg[bk]!==p[bk]){return false;}}
for(var j=0;j<presetNumKeys.length;j++){var nk=presetNumKeys[j];if(!approxEq(cfg[nk],p[nk])){return false;}}
return true;}
function matchingPresetLabel(cfg){for(var i=0;i<trailRidePresets.length;i++){if(matchesPreset(trailRidePresets[i],cfg)){return trailRidePresets[i].label;}}
return"Custom";}
function applyPresetToObject(baseCfg,p){var out=Object.assign({},baseCfg);for(var i=0;i<presetBoolKeys.length;i++){var bk=presetBoolKeys[i];out[bk]=p[bk];}
for(var j=0;j<presetNumKeys.length;j++){var nk=presetNumKeys[j];out[nk]=p[nk];}
return out;}
function stateConfig(){var s=mainItem.state;return{"gainsEnable":s.trailGainsEnable,"spinupCap":s.trailSpinupCapEnable,"airborneCap":s.trailAirborneCapEnable,"earlyHv":s.trailEarlyHvEnable,"aidedAhrs":s.trailAidedAhrsEnable,"slipTc":s.trailSlipTcEnable,"autoCalibrateKa":s.trailAutoCalibrateKaEnable,"massKg":s.trailMassKg,"loadGainUp":s.trailLoadGainUp,"loadGainDown":s.trailLoadGainDown,"loadBumpGain":s.trailLoadBumpGain,"loadVelocityDamping":s.trailLoadVelocityDamping,"loadDeadband":s.trailLoadDeadband,"thetaMaxUpDeg":s.trailThetaMaxUpDeg,"thetaMaxDownDeg":s.trailThetaMaxDownDeg,"thetaLoadRate":s.trailThetaLoadRate,"thetaLoadReleaseRate":s.trailThetaLoadReleaseRate,"thetaLoadReversalBoost":s.trailThetaLoadReversalBoost,"loadSpeedBoost":s.trailLoadSpeedBoost,"loadSteepRamp":s.trailLoadSteepRamp,"minSpeedMS":s.trailMinSpeedMS,"observerTauS":s.trailObserverTauS,"ffLoadGain":s.trailFfLoadGain,"ffHitGain":s.trailFfHitGain,"ffSlewAPerS":s.trailFfSlewAPerS,"hvMarginV":s.trailHvMarginV,"thetaBrakeMaxDeg":s.trailThetaBrakeMaxDeg,"brakeIDeadbandA":s.trailBrakeIDeadbandA,"brakeIRefA":s.trailBrakeIRefA,"brakeKDescent":s.trailBrakeKDescent,"brakeDescentFloor":s.trailBrakeDescentFloor,"turnKDegPerG":s.trailTurnKDegPerG,"turnCMaxG":s.trailTurnCMaxG,"turnAttenUp":s.trailTurnAttenUp,"turnAttenDown":s.trailTurnAttenDown,"turnFfDerateGain":s.trailTurnFfDerateGain,"gainSchedDeltaP":s.trailGainSchedDeltaP,"gainSchedDeltaR":s.trailGainSchedDeltaR,"gainSchedDeltaI":s.trailGainSchedDeltaI,"gainSchedTauS":s.trailGainSchedTauS,"antiWindupGain":s.trailAntiWindupGain,"aidedAhrsStrength":s.trailAidedAhrsStrength,"slipTcThreshold":s.trailSlipTcThreshold,"slipTcDerate":s.trailSlipTcDerate};}
function draftConfig(){return{"gainsEnable":trailPage.draftGainsEnable,"spinupCap":trailPage.draftSpinupCap,"airborneCap":trailPage.draftAirborneCap,"earlyHv":trailPage.draftEarlyHv,"aidedAhrs":trailPage.draftAidedAhrs,"slipTc":trailPage.draftSlipTc,"autoCalibrateKa":trailPage.draftAutoCalibrateKa,"massKg":trailPage.draftMassKg,"loadGainUp":trailPage.draftLoadGainUp,"loadGainDown":trailPage.draftLoadGainDown,"loadBumpGain":trailPage.draftLoadBumpGain,"loadVelocityDamping":trailPage.draftLoadVelocityDamping,"loadDeadband":trailPage.draftLoadDeadband,"thetaMaxUpDeg":trailPage.draftThetaMaxUpDeg,"thetaMaxDownDeg":trailPage.draftThetaMaxDownDeg,"thetaLoadRate":trailPage.draftThetaLoadRate,"thetaLoadReleaseRate":trailPage.draftThetaLoadReleaseRate,"thetaLoadReversalBoost":trailPage.draftThetaLoadReversalBoost,"loadSpeedBoost":trailPage.draftLoadSpeedBoost,"loadSteepRamp":trailPage.draftLoadSteepRamp,"minSpeedMS":trailPage.draftMinSpeedMS,"observerTauS":trailPage.draftObserverTauS,"ffLoadGain":trailPage.draftFfLoadGain,"ffHitGain":trailPage.draftFfHitGain,"ffSlewAPerS":trailPage.draftFfSlewAPerS,"hvMarginV":trailPage.draftHvMarginV,"thetaBrakeMaxDeg":trailPage.draftThetaBrakeMaxDeg,"brakeIDeadbandA":trailPage.draftBrakeIDeadbandA,"brakeIRefA":trailPage.trailDraftBrakeIRefA,"brakeKDescent":trailPage.draftBrakeKDescent,"brakeDescentFloor":trailPage.draftBrakeDescentFloor,"turnKDegPerG":trailPage.draftTurnKDegPerG,"turnCMaxG":trailPage.draftTurnCMaxG,"turnAttenUp":trailPage.draftTurnAttenUp,"turnAttenDown":trailPage.draftTurnAttenDown,"turnFfDerateGain":trailPage.draftTurnFfDerateGain,"gainSchedDeltaP":trailPage.draftGainSchedDeltaP,"gainSchedDeltaR":trailPage.draftGainSchedDeltaR,"gainSchedDeltaI":trailPage.draftGainSchedDeltaI,"gainSchedTauS":trailPage.draftGainSchedTauS,"antiWindupGain":trailPage.draftAntiWindupGain,"aidedAhrsStrength":trailPage.draftAidedAhrsStrength,"slipTcThreshold":trailPage.draftSlipTcThreshold,"slipTcDerate":trailPage.draftSlipTcDerate};}
function refreshLivePresetLabel(){livePresetLabel=mainItem.state.trailConfigLoaded?matchingPresetLabel(stateConfig()):"";}
property Connections stateConnections:Connections{target:mainItem.state
function onTrailConfigLoadedChanged(){trailPresets.refreshLivePresetLabel();}
function onTrailConfigSynced(){trailPresets.refreshLivePresetLabel();}}}
property var state:QtObject{id:state
readonly property int comms_Info:1
readonly property int comms_RTDataIDs:2
readonly property int comms_Initialized:3
property int commsState:comms_Info
signal trailConfigSynced
onCommsStateChanged:{if(commsState==comms_Initialized){resetTrailConfigState();trailConfigPending=false;trailConfigWritePending=false;trailConfigWriteSentMs=0;commands.sendGetTrailConfig();}}
function resetTrailConfigState(){trailConfigLoaded=false;trailConfigPending=false;trailConfigRaw=null;trailConfigUnsaved=false;trailPersistStatus=0;trailSaveReadiness=0;trailTelemetryValid=false;trailTelemetryIntervalValid=false;trailObserverValid=false;trailObserverStatus=0;trailGateMask=0;trailLimitMask=0;trailLatchedGateMask=0;trailLatchedLimitMask=0;trailExpValidMask=0;trailMotorSampleAgeMs=0;trailIntervalSamples=0;trailLastTelemetryMs=0;trailTelemetryAgeMs=0;trailRlsValid=false;trailRlsKaEst=0;trailRlsArrEst=0;trailRPackOhm=0;trailRSEstOhm=0;trailFocDutyPred=0;trailLearnedMassKg=0;trailExpectedWriteCrc=-1;trailPendingWriteCount=0;trailContactReceived=false;trailContactValid=false;trailContactSamples=0;trailContactFlags=0;trailContactLatchedFlags=0;trailContactLastMs=0;trailContactAgeMs=0;}
property bool trailConfigLoaded:false
property bool trailConfigPending:false
property bool trailConfigWritePending:false
property bool trailConfigUnsaved:false
property int trailPersistStatus:0
property int trailSaveReadiness:0
readonly property var trailPersistStatusLabels:["Synced","Unsaved in RAM","Saving...","EEPROM save failed (RAM only)"]
readonly property var trailSaveReadinessLabels:["Settling after stop...","Stop riding to save","Stop wheel to save","EEPROM busy","Ready to save"]
property bool isParked:commsState===comms_Initialized&&trailTelemetryValid&&trailSaveReadiness===4
property real trailConfigWriteSentMs:0
property real trailExpectedWriteCrc:-1
property int trailPendingWriteCount:0
property string trailConfigWriteStatus:"Not loaded"
property var trailConfigRaw:null
property real trailConfigCrc32:0
property bool trailGainsEnable:true
property bool trailSpinupCapEnable:false
property bool trailAirborneCapEnable:false
property bool trailEarlyHvEnable:false
property bool trailAidedAhrsEnable:false
property bool trailSlipTcEnable:false
property bool trailAutoCalibrateKaEnable:false
property int trailConfigFlagsExtra:0
property real trailMassKg:85.0
property real trailLoadGainUp:0.8
property real trailLoadGainDown:0.8
property real trailLoadBumpGain:0.0
property real trailLoadVelocityDamping:0.0
property real trailLoadDeadband:0.35
property real trailThetaMaxUpDeg:3.0
property real trailThetaMaxDownDeg:3.0
property real trailThetaLoadRate:12.0
property real trailThetaLoadReleaseRate:15.0
property real trailThetaLoadReversalBoost:1.0
property real trailLoadSpeedBoost:0.0
property real trailLoadSteepRamp:0.0
property real trailMinSpeedMS:0.8
property real trailObserverTauS:0.12
property real trailFfLoadGain:0.0
property real trailFfHitGain:0.25
property real trailFfSlewAPerS:250.0
property real trailHvMarginV:2.0
property real trailThetaBrakeMaxDeg:0.5
property real trailBrakeIDeadbandA:3.0
property real trailBrakeIRefA:30.0
property real trailBrakeKDescent:0.4
property real trailBrakeDescentFloor:0.25
property real trailTurnKDegPerG:4.0
property real trailTurnCMaxG:0.8
property real trailTurnAttenUp:0.4
property real trailTurnAttenDown:0.2
property real trailTurnFfDerateGain:0.6
property real trailGainSchedDeltaP:0.25
property real trailGainSchedDeltaR:0.20
property real trailGainSchedDeltaI:0.20
property real trailGainSchedTauS:0.30
property real trailAntiWindupGain:4.0
property real trailAidedAhrsStrength:1.0
property real trailSlipTcThreshold:0.9
property real trailSlipTcDerate:0.5
property bool trailTelemetryValid:false
property bool trailTelemetryIntervalValid:false
property bool trailObserverValid:false
property int trailObserverStatus:0
readonly property var trailObserverStatusLabels:["Standby · Parked (READY)","Standby · Startup","Standby · Disabled","Paused · Flywheel","Paused · Darkride","Paused · Reverse stop","Re-priming · Wheelslip","Priming · Tick 1","Active · Primed","Paused · Invalid inputs"]
readonly property var trailGateFlagLabels:[[0x01,"TrailFeel"],[0x02,"Running"],[0x04,"Mode OK"],[0x08,"Upright"],[0x10,"No RevStop"],[0x20,"Observer"],[0x80,"Active"],[0x200,"EEPROM Err"],[0x80000000,"Protect/Fault"]]
readonly property var trailLimitFlagLabels:[[0x01,"Wheelslip"],[0x02,"PB Duty"],[0x04,"PB Speed"],[0x08,"PB Volt"],[0x10,"PB Temp"],[0x20,"PB Err"],[0x40,"Centering"],[0x80,"Theta Clamp"],[0x100,"Slew Limit"],[0x200,"Tick 1 Mask"],[0x400,"Protect Release"],[0x800,"Spinup Cap"],[0x1000,"Airborne Cap"],[0x2000,"Early HV"],[0x4000,"Slip TC"]]
readonly property var trailExpFlagLabels:[[0x01,"IMU"],[0x02,"Curvature"],[0x04,"AHRS"],[0x08,"Aided AHRS"],[0x10,"RLS"],[0x20,"R_pack"],[0x40,"R_s"],[0x80,"Contact"]]
property real trailGateMask:0
property real trailLimitMask:0
property real trailLatchedGateMask:0
property real trailLatchedLimitMask:0
property real trailExpValidMask:0
property int trailMotorSampleAgeMs:0
property int trailSourceQuality:0
property int trailImuAgeMs:(trailSourceQuality&31)-1
property real trailImuSeq:0
property real trailMainSeq:0
property int trailIntervalSamples:0
property real trailLastTelemetryMs:0
property int trailTelemetryAgeMs:0
property real trailVVesc:0
property real trailGyroAxle:0
property real trailVBoard:0
property real trailIqMeas:0
property real trailIqMeasMin:0
property real trailIqMeasMax:0
property real trailAMeasBoard:0
property real trailAFreeBoard:0
property real trailALoad:0
property real trailALoadMin:0
property real trailALoadMax:0
property real trailSv:0
property real trailOptionalCurrent:0
property bool trailLoadKnown:trailHudLive&&trailObserverValid&&(trailSourceQuality&32)!==0&&trailMotorSampleAgeMs<=15&&Number.isFinite(trailALoad)
property real trailThetaLoadActive:0
property real trailThetaLoadPeakAbs:0
property real trailSetpointActive:0
property real trailICmdActive:0
property real trailAccelNormG:0
property real trailAccelNormMinG:0
property real trailFzWorld:0
property real trailFzWorldMax:0
property real trailSlipImu:0
property real trailCurvatureRate:0
property real trailPitchAided:0
property real trailRollAided:0
property real trailPitchUnaided:0
property real trailRollUnaided:0
property bool trailRlsValid:false
property real trailRlsKaEst:0
property real trailRlsArrEst:0
property real trailRlsKvEst:0
property real trailRPackOhm:0
property real trailRSEstOhm:0
property real trailFocDutyPred:0
property real trailLearnedMassKg:0
function formatTrailNum(val,dec){return trailTelemetryValid&&Number.isFinite(val)?val.toFixed(dec):"--";}
function formatTrailUnit(cond,val,dec,suffix){return cond&&trailTelemetryValid&&Number.isFinite(val)?val.toFixed(dec)+suffix:"--";}
function trailObserverStatusText(){if(!trailTelemetryValid){return"Waiting telemetry";}var label=trailObserverStatusLabels[trailObserverStatus]??("Status %1".arg(trailObserverStatus));return trailTelemetryAgeMs>500?"%1 (stale)".arg(label):label;}
function formatTrailFlags(mask,table,emptyText){var u=mask>>>0;var out=[];for(var i=0;i<table.length;i++){if((u&(table[i][0]>>>0))!==0){out.push(table[i][1]);}}return out.length>0?"%1 (0x%2)".arg(out.join(", ")).arg(u.toString(16)):emptyText;}
property bool trailContactReceived:false
property bool trailContactValid:false
property int trailContactSamples:0
property int trailContactResetGen:0
property int trailContactRegime:0
property int trailContactFlags:0
property int trailContactLatchedFlags:0
property real trailContactLastMs:0
property int trailContactAgeMs:0
property real trailContactNormalLoadG:NaN
property real trailContactObstacleMem:NaN
property real trailContactTractionMin:NaN
property real trailContactRunawaySpinMax:NaN
property real trailContactObstacleMax:NaN
property real trailContactAdmitExcessMax:NaN
property real trailContactSlipMedMax:NaN
property real trailContactAidTrust:NaN
property real trailContactMassRatio:NaN
property int trailContactSpinEpisodes:0
property int trailContactAirEpisodes:0
property int trailContactObsEpisodes:0
property int trailContactObsGe80Episodes:0
property int trailContactObsMaxMs:0
property int trailContactSpinMaxMs:0
property bool trailHudLive:trailTelemetryValid&&trailTelemetryAgeMs<=1500
property bool trailContactHudLive:trailContactReceived&&trailContactAgeMs<=1500
property string hudContactAlertText:{if(trailContactHudLive){if(trailContactRegime===2){return"AIRBORNE";}if(trailContactRegime===5){return"SPINUP";}if(trailContactRegime===4){return"WHEELSLIP";}if(trailContactRegime===6){return"OBSTACLE";}if(trailContactRegime===3){return"TOUCHDOWN";}if(trailContactRegime===1){return"DEWEIGHTED";}}return wheelslip?"WHEELSLIP":"";}
property string hudContactAlertColor:hudContactAlertText==="OBSTACLE"||hudContactAlertText==="TOUCHDOWN"||hudContactAlertText==="DEWEIGHTED"?Utility.getAppHexColor("orange"):Utility.getAppHexColor("red")
property string hudLimiterText:{if(setpointAdjustmentTypeString!==""){return setpointAdjustmentTypeString;}if(trailHudLive){var m=trailLimitMask>>>0;if((m&0x1000)!==0){return"airborne cap";}if((m&0x800)!==0){return"spinup cap";}if((m&0x2000)!==0){return"early hv";}if((m&0x4000)!==0){return"slip tc";}if((m&0x400)!==0){return"prot release";}if((m&0x80)!==0){return"theta clamp";}}return"";}
property int hudLimiterClass:{if(setpointAdjustmentTypeString!==""){return setpointAdjustmentClass;}if(trailHudLive){var m=trailLimitMask>>>0;if((m&0x3800)!==0){return sac_Error;}if((m&0x4480)!==0){return sac_Warning;}}return sac_Normal;}
property var trailSessionInfo:null
property real trailSessionReqMs:0
property bool trailCsvRecording:false
property real trailCsvStartMs:0
property int trailCsvSampleCount:0
property int trailCsvGeneration:0
property bool trailCsvUploading:false
property string trailCsvUploadStatus:""
property var trailCsvRows:[]
readonly property int trailCsvMaxRows:18000
function startTrailCsvRecording(){trailCsvGeneration++;trailCsvRows=[];trailCsvSampleCount=0;trailCsvStartMs=Date.now();trailCsvRecording=true;commands.sendGetTrailSessionInfo();}
function stopTrailCsvRecording(){trailCsvRecording=false;}
function clearTrailCsvRecording(){trailCsvGeneration++;trailCsvRecording=false;trailCsvRows=[];trailCsvSampleCount=0;}
function formatHexMask(val){return"0x"+("00000000"+(val>>>0).toString(16)).slice(-8);}
function formatHexMask16(val){return"0x"+("0000"+((val>>>0)&0xFFFF).toString(16)).slice(-4);}
function decodeBitmask(mask,defs){var u=mask>>>0;var out=[];for(var i=0;i<defs.length;i++){if((u&defs[i][0])!==0){out.push(defs[i][1]);}}return out.length>0?out.join(", "):"None";}
function contactRegimeLabel(r){return["Grounded","Deweighted","Airborne","Touchdown","WheelSlip","UnloadedSpin","Obstacle"][r]||("Regime "+r);}
function contactFlagLabels(mask){return decodeBitmask(mask,[[0x1,"Airborne"],[0x2,"ImpactV"],[0x4,"ImpactH"],[0x8,"RunawaySpin"],[0x10,"ObsBlocked"],[0x20,"AidedOri"],[0x40,"LowSpd"],[0x80,"ResAmbig"],[0x100,"MassValid"],[0x200,"KaUncal"],[0x400,"AhrsHold"],[0x800,"ReacqReady"]]);}
function formatCsvFloat(val){return Number.isFinite(val)?val.toFixed(6):"0.000000";}
function invalidateTrailSessionInfo(){trailSessionInfo=null;trailLearnedMassKg=0;trailSessionReqMs=0;if(commsState===comms_Initialized){trailSessionReqMs=Date.now();commands.sendGetTrailSessionInfo();}}
function receiveTrailSessionInfo(dv){if(dv.byteLength<38){return;}
var schema=dv.getUint16(2,true);if(schema!==1){return;}
trailSessionInfo={"schemaVersion":schema,"calibrationId":dv.getUint32(6,true)>>>0,"configCrc32":dv.getUint32(10,true)>>>0,"wheelRadiusM":dv.getFloat32(14,true),"massKg":dv.getFloat32(18,true),"torqueConstant":dv.getFloat32(22,true),"observerTauS":dv.getFloat32(26,true),"loadGain":dv.getFloat32(30,true),"thetaMaxDeg":dv.getFloat32(34,true)};}
function formatTrailCsvRow(dv,hostElapsedMs){var devLo=dv.getUint32(4,true);var devHi=dv.getUint32(8,true);var devTimeUs=Math.round(devHi*4294967296+devLo);var cols=[hostElapsedMs,devTimeUs,dv.getUint32(12,true)>>>0,dv.getUint32(16,true)>>>0,dv.getUint16(20,true),dv.getUint16(22,true),dv.getUint8(24),dv.getUint8(25)!==0?1:0,dv.getUint16(26,true),formatHexMask(dv.getUint32(28,true)),formatHexMask(dv.getUint32(32,true)),formatHexMask(dv.getUint32(36,true)),formatHexMask(dv.getUint32(40,true))];for(var off=44;off<120;off+=4){if(off!==80&&off!==88&&off!==96){cols.push(formatCsvFloat(dv.getFloat32(off,true)));}}
cols.push(formatHexMask(dv.getUint32(120,true)));for(var off2=124;off2<188;off2+=4){cols.push(formatCsvFloat(dv.getFloat32(off2,true)));}
var sourceQuality=dv.getUint8(83);cols.push(sourceQuality&31?String((sourceQuality&31)-1):"");cols.push(sourceQuality);cols.push(formatCsvFloat(dv.getFloat32(96,true)));
return cols.join(",");}
function buildTrailCsv(){var lines=[];var fw=board.getFwVersion();if(trailSessionInfo){lines.push("# schema_version="+trailSessionInfo.schemaVersion+" firmware="+fw[0]+"."+fw[1]+" mode=TrailFeel calibration_id="+trailSessionInfo.calibrationId+" config_crc32="+formatHexMask(trailSessionInfo.configCrc32)+" wheel_radius_m="+trailSessionInfo.wheelRadiusM+" mass_kg="+trailSessionInfo.massKg+" torque_constant_nm_per_a="+trailSessionInfo.torqueConstant+" observer_tau_s="+trailSessionInfo.observerTauS+" k_a="+trailSessionInfo.loadGain+" theta_max_deg="+trailSessionInfo.thetaMaxDeg);}
lines.push("host_elapsed_ms,device_time_us,imu_seq,main_seq,motor_sample_age_ms,interval_sample_count,mode,observer_valid,ride_state_raw,gate_mask,limit_mask,latched_gate_mask,latched_limit_mask,v_vesc_m_s,gyro_axle_rad_s,v_board_m_s,i_q_meas_a,a_meas_board_m_s2,a_free_board_m_s2,a_load_m_s2,s_v,theta_load_active_deg,setpoint_active_deg,i_cmd_active_a,a_load_min_m_s2,a_load_max_m_s2,i_q_meas_min_a,i_q_meas_max_a,theta_load_peak_abs_deg,experiments_valid_mask,accel_norm_g,accel_norm_min_g,f_z_world_mps2,f_z_world_max_mps2,slip_imu_mps2,curvature_grad_rate,pitch_aided_deg,roll_aided_deg,pitch_unaided_deg,roll_unaided_deg,rls_k_a_est,rls_a_rr_est,rls_k_v_est,r_pack_ohm,r_s_est_ohm,foc_duty_pred,imu_age_ms,source_quality,optional_current_a");for(var i=0;i<trailCsvRows.length;i++){lines.push(trailCsvRows[i]);}
return lines.join("\n")+"\n";}
function refreshTrailSampleAge(){var now=Date.now();if(trailLastTelemetryMs>0){trailTelemetryAgeMs=Math.max(0,Math.round(now-trailLastTelemetryMs));}if(trailContactLastMs>0){trailContactAgeMs=Math.max(0,Math.round(now-trailContactLastMs));}}
function expirePendingTrailWrite(){if(trailConfigWritePending&&trailConfigWriteSentMs>0&&(Date.now()-trailConfigWriteSentMs)>=3000){trailConfigPending=false;trailConfigWritePending=false;trailConfigWriteSentMs=0;trailExpectedWriteCrc=-1;trailConfigWriteStatus="Write timed out";}}
function receiveTrailConfig(dv,offset,ackStatus){if(dv.byteLength<offset+184){return;}
if((trailConfigWritePending||trailExpectedWriteCrc>=0)&&ackStatus===0){return;}
if(ackStatus!==0&&trailExpectedWriteCrc<0){trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);return;}
var magic=dv.getUint32(offset,true);var ver=dv.getUint16(offset+4,true);if(magic!==0x314C5254||ver!==3){if(ackStatus!==0&&trailPendingWriteCount>1){trailPendingWriteCount--;return;}trailConfigPending=false;trailConfigWritePending=false;trailConfigWriteSentMs=0;trailExpectedWriteCrc=-1;if(ackStatus!==0){trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);}trailConfigWriteStatus="Incompatible config";return;}
var recvdCrc=dv.getUint32(offset+180,true)>>>0;
if(ackStatus===4&&trailPendingWriteCount>1){trailPendingWriteCount--;return;}
if(ackStatus!==0&&ackStatus!==4&&recvdCrc!==trailExpectedWriteCrc){trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);return;}
var keepUnsaved=ackStatus===0&&trailConfigLoaded&&trailConfigUnsaved&&recvdCrc===trailConfigCrc32;
var bytes=new Uint8Array(dv.buffer,dv.byteOffset+offset,184);var copy=new Uint8Array(184);copy.set(bytes);trailConfigRaw=copy;trailConfigCrc32=recvdCrc;trailLearnedMassKg=0;trailConfigLoaded=true;trailConfigPending=false;trailConfigWritePending=false;trailConfigWriteSentMs=0;if(ackStatus!==0){trailExpectedWriteCrc=-1;trailPendingWriteCount=Math.max(0,trailPendingWriteCount-1);}var flags=dv.getUint8(offset+7);trailGainsEnable=!!(flags&0x02);trailSpinupCapEnable=!!(flags&0x04);trailAirborneCapEnable=!!(flags&0x08);trailEarlyHvEnable=!!(flags&0x10);trailAidedAhrsEnable=!!(flags&0x20);trailSlipTcEnable=!!(flags&0x40);trailAutoCalibrateKaEnable=!!(flags&0x80);trailConfigFlagsExtra=0;trailMassKg=dv.getFloat32(offset+16,true);trailObserverTauS=dv.getFloat32(offset+32,true);trailLoadGainUp=dv.getFloat32(offset+36,true);trailLoadVelocityDamping=dv.getFloat32(offset+40,true);trailLoadDeadband=dv.getFloat32(offset+44,true);trailThetaMaxUpDeg=dv.getFloat32(offset+48,true);trailThetaLoadRate=dv.getFloat32(offset+52,true);trailThetaLoadReleaseRate=dv.getFloat32(offset+56,true);trailMinSpeedMS=dv.getFloat32(offset+60,true);trailFfLoadGain=dv.getFloat32(offset+64,true);trailFfHitGain=dv.getFloat32(offset+68,true);trailFfSlewAPerS=dv.getFloat32(offset+72,true);trailHvMarginV=dv.getFloat32(offset+80,true);trailThetaBrakeMaxDeg=dv.getFloat32(offset+84,true);trailBrakeIDeadbandA=dv.getFloat32(offset+88,true);trailBrakeIRefA=dv.getFloat32(offset+92,true);trailBrakeKDescent=dv.getFloat32(offset+96,true);trailBrakeDescentFloor=dv.getFloat32(offset+100,true);trailTurnKDegPerG=dv.getFloat32(offset+104,true);trailTurnCMaxG=dv.getFloat32(offset+108,true);trailTurnAttenUp=dv.getFloat32(offset+112,true);trailTurnAttenDown=dv.getFloat32(offset+116,true);trailTurnFfDerateGain=dv.getFloat32(offset+120,true);trailGainSchedDeltaP=dv.getFloat32(offset+124,true);trailGainSchedDeltaR=dv.getFloat32(offset+128,true);trailGainSchedDeltaI=dv.getFloat32(offset+132,true);trailGainSchedTauS=dv.getFloat32(offset+136,true);trailAntiWindupGain=dv.getFloat32(offset+140,true);trailAidedAhrsStrength=dv.getFloat32(offset+144,true);trailSlipTcThreshold=dv.getFloat32(offset+148,true);trailSlipTcDerate=dv.getFloat32(offset+152,true);trailLoadGainDown=dv.getFloat32(offset+156,true);trailLoadBumpGain=dv.getFloat32(offset+160,true);trailThetaMaxDownDeg=dv.getFloat32(offset+164,true);trailThetaLoadReversalBoost=dv.getFloat32(offset+168,true);trailLoadSpeedBoost=dv.getFloat32(offset+172,true);trailLoadSteepRamp=dv.getFloat32(offset+176,true);if(ackStatus===1){trailConfigUnsaved=true;trailConfigWriteStatus="Applied in RAM";}else if(ackStatus===2){trailConfigUnsaved=false;trailConfigWriteStatus="Saved to EEPROM";}else if(ackStatus===3){trailConfigUnsaved=true;trailConfigWriteStatus="RAM ok, EEPROM failed";}else if(ackStatus===4){trailConfigWriteStatus="Rejected";}else if(keepUnsaved){trailConfigUnsaved=true;trailConfigWriteStatus="Applied in RAM";}else{trailConfigUnsaved=false;trailConfigWriteStatus="Synced";}
trailConfigSynced();trailSessionReqMs=Date.now();commands.sendGetTrailSessionInfo();}
function receiveTrailTelemetry(dv,offset){if(dv.byteLength<188){return;}
var schema=dv.getUint16(2,true);if(schema!==1){return;}
trailSourceQuality=dv.getUint8(83);trailOptionalCurrent=dv.getFloat32(96,true);trailImuSeq=dv.getUint32(12,true)>>>0;trailMainSeq=dv.getUint32(16,true)>>>0;trailMotorSampleAgeMs=dv.getUint16(20,true);trailIntervalSamples=dv.getUint16(22,true);trailTelemetryIntervalValid=trailIntervalSamples>0;trailObserverValid=dv.getUint8(25)!==0;trailObserverStatus=dv.getUint8(80);trailPersistStatus=dv.getUint8(81);trailSaveReadiness=dv.getUint8(82);trailGateMask=dv.getUint32(28,true)>>>0;trailLimitMask=dv.getUint32(32,true)>>>0;trailLatchedGateMask=dv.getUint32(36,true)>>>0;trailLatchedLimitMask=dv.getUint32(40,true)>>>0;trailVVesc=dv.getFloat32(44,true);trailGyroAxle=dv.getFloat32(48,true);trailVBoard=dv.getFloat32(52,true);trailIqMeas=dv.getFloat32(56,true);trailAMeasBoard=dv.getFloat32(60,true);trailAFreeBoard=dv.getFloat32(64,true);trailALoad=dv.getFloat32(68,true);trailSv=dv.getFloat32(72,true);trailThetaLoadActive=dv.getFloat32(76,true);trailSetpointActive=dv.getFloat32(84,true);var learnedMass=dv.getFloat32(88,true);trailLearnedMassKg=Number.isFinite(learnedMass)?learnedMass:0;trailICmdActive=dv.getFloat32(92,true);trailALoadMin=dv.getFloat32(100,true);trailALoadMax=dv.getFloat32(104,true);trailIqMeasMin=dv.getFloat32(108,true);trailIqMeasMax=dv.getFloat32(112,true);trailThetaLoadPeakAbs=dv.getFloat32(116,true);var expMask=dv.getUint32(120,true)>>>0;trailExpValidMask=expMask;trailAccelNormG=dv.getFloat32(124,true);trailAccelNormMinG=dv.getFloat32(128,true);trailFzWorld=dv.getFloat32(132,true);trailFzWorldMax=dv.getFloat32(136,true);trailSlipImu=dv.getFloat32(140,true);trailCurvatureRate=dv.getFloat32(144,true);trailPitchAided=dv.getFloat32(148,true);trailRollAided=dv.getFloat32(152,true);trailPitchUnaided=dv.getFloat32(156,true);trailRollUnaided=dv.getFloat32(160,true);trailRlsValid=(expMask&0x10)!==0;trailRlsKaEst=dv.getFloat32(164,true);trailRlsArrEst=dv.getFloat32(168,true);trailRlsKvEst=dv.getFloat32(172,true);trailRPackOhm=dv.getFloat32(176,true);trailRSEstOhm=dv.getFloat32(180,true);trailFocDutyPred=dv.getFloat32(184,true);trailTelemetryValid=true;trailLastTelemetryMs=Date.now();trailTelemetryAgeMs=0;if(trailCsvRecording){if(trailCsvRows.length>=trailCsvMaxRows){trailCsvRows.shift();}
trailCsvRows.push(formatTrailCsvRow(dv,Math.max(0,Math.round(trailLastTelemetryMs-trailCsvStartMs))));trailCsvSampleCount=trailCsvRows.length;}
if(trailConfigLoaded&&!trailConfigPending&&!trailConfigWritePending){var persistLabel=trailPersistStatusLabels[trailPersistStatus]??"Synced";trailConfigUnsaved=(trailPersistStatus===1||trailPersistStatus===3);if(trailPersistStatus===0){if(trailConfigWriteStatus!=="Saved to EEPROM"){trailConfigWriteStatus=persistLabel;}}else{trailConfigWriteStatus=persistLabel;}}}
function receiveTrailContactTelemetry(dv){if(dv.byteLength<72){return;}
var schema=dv.getUint16(2,true);if(schema!==1){return;}
trailContactSamples=dv.getUint16(12,true);trailContactResetGen=dv.getUint16(14,true);trailContactRegime=dv.getUint8(16);trailContactValid=dv.getUint8(17)!==0;trailContactFlags=dv.getUint16(18,true);trailContactLatchedFlags=dv.getUint16(20,true);trailContactNormalLoadG=dv.getFloat32(24,true);trailContactObstacleMem=dv.getFloat32(28,true);trailContactTractionMin=dv.getFloat32(32,true);trailContactRunawaySpinMax=dv.getFloat32(36,true);trailContactObstacleMax=dv.getFloat32(40,true);trailContactAdmitExcessMax=dv.getFloat32(44,true);trailContactSlipMedMax=dv.getFloat32(48,true);trailContactAidTrust=dv.getFloat32(52,true);trailContactMassRatio=dv.getFloat32(56,true);trailContactSpinEpisodes=dv.getUint16(60,true);trailContactAirEpisodes=dv.getUint16(62,true);trailContactObsEpisodes=dv.getUint16(64,true);trailContactObsGe80Episodes=dv.getUint16(66,true);trailContactObsMaxMs=dv.getUint16(68,true);trailContactSpinMaxMs=dv.getUint16(70,true);trailContactReceived=true;trailContactLastMs=Date.now();trailContactAgeMs=0;}
property int ticksPerSecond
readonly property int cap_Lights:1
readonly property int cap_LightsExternal:2
property bool capLights
property bool capLightsExternal
function setCapabilities(caps){capLights=caps&cap_Lights;capLightsExternal=caps&cap_LightsExternal;}
readonly property int s_Disabled:0
readonly property int s_Startup:1
readonly property int s_Ready:2
readonly property int s_Running:3
readonly property int s_Connecting:254
readonly property int s_Disconnected:255
readonly property var pkgStateToString:new Map([[s_Disabled,"DISABLED"],[s_Startup,"STARTUP"],[s_Ready,"READY"],[s_Running,"RUNNING"],[s_Connecting,"CONNECTING..."],[s_Disconnected,"DISCONNECTED"],])
property int pkgState:s_Connecting
property string pkgStateString:pkgStateToString.get(pkgState)??"UNKNOWN (%1)".arg(pkgState)
readonly property int m_Normal:0
readonly property int m_Handtest:1
readonly property int m_Flywheel:2
property int pkgMode:m_Normal
property string pkgModeString:{if(pkgState!=s_Disconnected){if(pkgMode==m_Flywheel){return"FLYWHEEL";}else if(pkgMode==m_Handtest){return"HANDTEST";}}
return"";}
readonly property int fs_None:0
readonly property int fs_Left:1
readonly property int fs_Right:2
property int fpState:fs_None
onFpStateChanged:{leftSensor.on=false;rightSensor.on=false;if(fpState&fs_Left){leftSensor.on=true;}
if(fpState&fs_Right){rightSensor.on=true;}}
readonly property int sat_None:0
readonly property int sat_Centering:1
readonly property int sat_ReverseStop:2
readonly property int sat_Speed:5
readonly property int sat_Duty:6
readonly property int sat_PushbackError:7
readonly property int sat_HighVoltage:10
readonly property int sat_LowVoltage:11
readonly property int sat_Temperature:12
readonly property int sac_Normal:0
readonly property int sac_Warning:1
readonly property int sac_Error:2
readonly property var setpointAdjustmentTypeToString:new Map([[sat_None,""],[sat_Centering,"centering"],[sat_ReverseStop,"reverse stop"],[sat_Speed,"pushback: speed"],[sat_Duty,"pushback: duty"],[sat_PushbackError,"pushback: error"],[sat_HighVoltage,"pushback: high voltage"],[sat_LowVoltage,"pushback: low voltage"],[sat_Temperature,"pushback: temperature"],])
property int setpointAdjustmentType:sat_None
property string setpointAdjustmentTypeString
property int setpointAdjustmentClass
onSetpointAdjustmentTypeChanged:{setpointAdjustmentClass=setpointAdjustmentType>=sat_HighVoltage?sac_Error:setpointAdjustmentType>=sat_Speed?sac_Warning:sac_Normal;setpointAdjustmentTypeString=setpointAdjustmentTypeToString.get(setpointAdjustmentType)??"unknown (%1)".arg(setpointAdjustmentType);}
readonly property int sc_None:0
readonly property int sc_Pitch:1
readonly property int sc_Roll:2
readonly property int sc_SensorHalf:3
readonly property int sc_SensorFull:4
readonly property int sc_ReverseStop:5
readonly property int sc_Quickstop:6
readonly property int sc_ImuTimeout:7
readonly property var stopConditionToString:new Map([[sc_None,""],[sc_Pitch,"Pitch"],[sc_Roll,"Roll"],[sc_SensorHalf,"Sensor Half"],[sc_SensorFull,"Sensor Full"],[sc_ReverseStop,"Reverse Stop"],[sc_Quickstop,"Quickstop"],[sc_ImuTimeout,"IMU Timeout"],])
property int stopCondition:sc_None
property string stopConditionString:stopConditionToString.get(stopCondition)??"unknown (%1)".arg(stopCondition)
property bool darkride:false
property bool wheelslip:false
property bool charging:false
readonly property var beepReasonToString:new Map([[0,""],[1,"Low Voltage"],[2,"High Voltage"],[3,"Controller Temp"],[4,"Motor Temp"],[5,"Overcurrent"],[6,"Duty Cycle"],[7,"Foot Sensors"],[8,"Low Battery"],[9,"Board Idle"],[10,"Other"],[11,"Speed"],[12,"BMS: Cell Under Temp"],[13,"BMS: Cell Over Temp"],[14,"BMS: Cell Low Voltage"],[15,"BMS: Cell High Voltage"],[16,"BMS: Cell Balance"],[17,"BMS: Connection Error"],[18,"BMS: BMS Temp"],[19,"Firmware Fault"],])
property int beepReason:0
property string beepReasonString:beepReasonToString.get(beepReason)??"unknown (%1)".arg(beepReason)
property bool pkgStateIsError:![s_Startup,s_Ready,s_Running,s_Connecting].includes(pkgState)
property bool configLoadingError:false
property bool fatalError:false
property bool isError:pkgStateIsError||configLoadingError||fatalError
property var timeReference
function ticksToMsSinceEpoch(t){if(timeReference===undefined){return undefined;}
return timeReference+t*1000/ticksPerSecond;}
function setTimeReference(t){var timeRef=ticksToMsSinceEpoch(t);var now=Date.now();if(timeRef===undefined||timeRef<now-8000){timeReference=now-t*1000/ticksPerSecond;}}
property var rtDataIdleItems:[]
property var rtDataRuntimeItems:[]
property var rtDataAllItems:[]
property var rtData:newRtData();function newRtData(values){let newData=new Proxy({},{get:function(target,name){return target.hasOwnProperty(name)?target[name]:NaN;}});if(!values){return newData;}
var names=rtDataAllItems;for(var i=0;i<names.length;i++){newData[names[i]]=values[i];}
return newData;}}
QtObject{id:alerts
property real activeAlertsMask:0
property int activeAlertHighlight:0
property int activeAlertCount:0
property bool isFatalActive:false
property var activeAlerts:[]
property int activeFwFaultCode:0
property string activeFwFaultName:""
property var alertsLog:new Map()
property int lastAlertsLogTicks:0
signal alertAdded(var alert)
property Connections connections:Connections{target:state
function onTimeReferenceChanged(){alerts.lastAlertsLogTicks=0;}}
readonly property int alert_fwFault:1
readonly property int alert_imuTimeout:2
readonly property var alertData:new Map([[0,{"name":"None","severity":"INFO",}],[alert_fwFault,{"name":"Fault","severity":"FATAL",}],[alert_imuTimeout,{"name":"IMU Timeout","severity":"ERROR",}],])
readonly property var severityColors:new Map([["FATAL",Utility.getAppHexColor("red")],["ERROR",Utility.getAppHexColor("red")],["WARNING",Utility.getAppHexColor("orange")],["INFO",Utility.getAppHexColor("lightText")],])
property Timer alertsListPollTimer:Timer{running:state.commsState===state.comms_Initialized
repeat:true
interval:500
triggeredOnStart:true
onTriggered:{commands.sendAlertsList(alerts.lastAlertsLogTicks?alerts.lastAlertsLogTicks:undefined);}}
function getActiveAlertData(alertId){if(alertId==alert_fwFault){var data=Object.assign({},alertData.get(alertId));data.name=data.name+": "+activeFwFaultName;return data;}else{return alertData.get(alertId);}}
function getAlertLogData(alertId,data){return alertData.get(alertId);}
function updateActiveAlerts(){var active=[];var highlight=0;var fatal=false;alertData.forEach(function(data,id){if(id===0||!(activeAlertsMask&(1<<(id-1)))){return;}
active.push(id);if(!highlight||(data.severity==="FATAL"&&!fatal)){highlight=id;}
if(data.severity==="FATAL"){fatal=true;}});activeAlertHighlight=highlight;activeAlertCount=active.length;isFatalActive=fatal;activeAlerts=active;}
function receiveAlertsList(dv,ind){activeAlertsMask=dv.getUint32(ind);ind+=4;ind+=4;activeFwFaultCode=dv.getUint8(ind++);if(activeFwFaultCode>0){[activeFwFaultName,ind]=commands.getString(dv,ind);}else{activeFwFaultName="";}
updateActiveAlerts();var count=dv.getUint8(ind++);var ids=[];for(var i=0;i<count;i++){var ticks=dv.getUint32(ind);ind+=4;var record={"ticks":ticks,"id":dv.getUint8(ind++),"active":dv.getUint8(ind++)&0x1,"code":dv.getUint8(ind++),};if(record.code>0){[record.text,ind]=commands.getString(dv,ind);}
var realTime=state.ticksToMsSinceEpoch(ticks);if(realTime===undefined){break;}
record.time=realTime;var key="%1_%2_%3".arg(ticks).arg(record.id).arg(record.active);if(alertsLog.has(key)&&Math.abs(realTime-alertsLog.get(key).time)<5000){continue;}
alertsLog.set(key,record);lastAlertsLogTicks=ticks;alertAdded(record);}}
function clearFatalError(){commands.sendAlertsClearFatal();}}
QtObject{id:lights
property bool enabled:state.capLights
property bool lcm:state.capLightsExternal
property bool on:false
property bool headlightsOn:false}
property real unit:width*0.1
property real fontSizeBig:0.4*unit
property real fontSizeNormal:0.35*unit
property real fontSizeSmall:0.3*unit
property real fontSizeSuperSmall:0.25*unit
anchors.fill:parent
component NText:Text{color:Utility.getAppHexColor("normalText")}
component LText:Text{color:Utility.getAppHexColor("lightText")}
component DText:Text{color:Utility.getAppHexColor("disabledText")}
property real toolButtonSize:36
component FloatingToolButton:RoundButton{id:button
anchors.margins:toolButtonSize/10
width:size
height:size
padding:0
leftInset:0
rightInset:0
topInset:0
bottomInset:0
property Path iconPath
property Path fillIconPath
property real size:toolButtonSize
property real iconSize:size*0.7
property color strokeColor:Utility.getAppHexColor("normalText")
property color fillColor:Utility.getAppHexColor("normalText")
property color bgColor:Utility.getAppHexColor("darkBackground")
property var customBgColor
onIconPathChanged:iconCanvas.requestPaint()
onFillIconPathChanged:iconCanvas.requestPaint()
contentItem:Item{Canvas{id:iconCanvas
anchors.centerIn:parent
implicitWidth:iconSize
implicitHeight:iconSize
contextType:"2d"
onPaint:{var context=getContext("2d");context.reset();if(iconPath){context.strokeStyle=button.strokeColor;context.lineCap="round";iconPath.scale=Qt.size(iconSize/50,iconSize/50);context.path=iconPath;context.lineWidth=2;context.stroke();}
if(fillIconPath){context.fillStyle=button.fillColor;fillIconPath.scale=Qt.size(iconSize/50,iconSize/50);context.path=fillIconPath;context.fill();}}}}
background:Rectangle{id:buttonBg
radius:parent.width/2
opacity:0.9
color:button.customBgColor??button.bgColor
states:[State{name:"change"
when:button.pressed&&!button.customBgColor
PropertyChanges{target:buttonBg;color:Utility.getAppHexColor("lightestBackground");}}]
transitions:Transition{ColorAnimation{property:"color";duration:200;easing.type:Easing.InOutCirc;}}}}
component ToolButton:FloatingToolButton{anchors.margins:0
bgColor:Utility.getAppHexColor("normalBackground")}
component CloseToolButton:FloatingToolButton{iconPath:Path{PathSvg{path:"M 15 15 L 35 35 M 15 35 L 35 15"}}}
component Dial:Item{id:dial
property real lineWidth:width*0.075
property real maxValue
property real minValue
property real value
property real topValue
property real secondaryValue:NaN
property string secondaryColor:""
property real warnThresholdAbs:0
property bool allowNegative:false
property string valueUnit:""
property real valueFontSize:fontSizeNormal
property real valueAngle:value>0?Math.min(360*value/maxValue,360):Math.max(360*value/-minValue,-360)
property real topAngle:Math.min(360*topValue/maxValue,360)
property real secondaryAngle:(!allowNegative&&Number.isFinite(secondaryValue)&&Number.isFinite(value)&&secondaryValue>value+3&&maxValue>0)?Math.min(Math.max(360*secondaryValue/maxValue,0),360):0
property real topAngleRads:topAngle*Math.PI/180
property real dialRadius:width*0.3
Behavior on value{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
Behavior on topValue{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
Behavior on secondaryAngle{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
onValueAngleChanged:canvas.requestPaint();onTopAngleChanged:canvas.requestPaint();onSecondaryAngleChanged:canvas.requestPaint();Canvas{id:canvas
anchors.fill:parent
contextType:"2d"
Path{id:dialBackground
PathAngleArc{centerX:width*0.5
centerY:centerX
radiusX:dialRadius+lineWidth*0.5
radiusY:radiusX
startAngle:-270
sweepAngle:360}}
Path{id:topFill
PathAngleArc{centerX:width*0.5
centerY:centerX
radiusX:dialRadius+lineWidth*0.5
radiusY:radiusX
startAngle:-270
sweepAngle:topAngle}}
Path{id:secondaryFill
PathAngleArc{centerX:width*0.5
centerY:centerX
radiusX:dialRadius+lineWidth*0.5
radiusY:radiusX
startAngle:-270
sweepAngle:secondaryAngle}}
Path{id:valueFill
PathAngleArc{centerX:width*0.5
centerY:centerX
radiusX:dialRadius+lineWidth*0.5
radiusY:radiusX
startAngle:-270
sweepAngle:valueAngle}}
onPaint:{var context=getContext("2d");context.reset();context.lineWidth=lineWidth;context.strokeStyle=Utility.getAppHexColor("lightBackground");context.path=dialBackground;context.stroke();if(!allowNegative){context.strokeStyle=Utility.getAppHexColor("lightestBackground");context.path=topFill;context.stroke();}
if(!allowNegative&&secondaryAngle>valueAngle&&secondaryAngle>0){context.save();context.lineWidth=lineWidth*0.45;context.globalAlpha=0.75;context.strokeStyle=secondaryColor.length>0?secondaryColor:Utility.getAppHexColor("orange");context.path=secondaryFill;context.stroke();context.restore();}
if(warnThresholdAbs>0&&Math.abs(value)>warnThresholdAbs){context.strokeStyle=Utility.getAppHexColor("orange");}else{if(valueAngle>0){context.strokeStyle=Utility.getAppHexColor("lightAccent");}else{context.strokeStyle=Utility.getAppHexColor("green");}}
context.path=valueFill;context.stroke();}}
Rectangle{id:secondaryMarker
width:2
height:1.3*lineWidth
anchors.horizontalCenter:parent.horizontalCenter
anchors.top:parent.verticalCenter
anchors.topMargin:dialRadius
visible:!allowNegative&&secondaryAngle>valueAngle+4
z:3
color:secondaryColor.length>0?secondaryColor:Utility.getAppHexColor("orange")
transform:Rotation{origin.x:1;origin.y:-dialRadius;angle:secondaryAngle}
antialiasing:true}
Rectangle{id:zeroMarker
width:1
height:1.3*lineWidth
anchors.horizontalCenter:parent.horizontalCenter
anchors.top:parent.verticalCenter
anchors.topMargin:dialRadius
z:1
color:Utility.getAppHexColor("lightText")}
Rectangle{id:topMarker
width:1
height:1.3*lineWidth
anchors.horizontalCenter:parent.horizontalCenter
anchors.top:parent.verticalCenter
anchors.topMargin:dialRadius
visible:!allowNegative&&topAngle>0
z:3
color:Utility.getAppHexColor("lightText")
transform:Rotation{origin.x:0;origin.y:-dialRadius;angle:topAngle}
antialiasing:true}
LText{id:valueText
anchors.centerIn:parent
font.pixelSize:valueFontSize
horizontalAlignment:Text.AlignHCenter
text:round(parent.value)}
DText{id:valueUnit
anchors.left:valueText.right
anchors.baseline:valueText.baseline
anchors.leftMargin:font.pixelSize*0.1
font.pixelSize:fontSizeSmall
text:parent.valueUnit}
LText{id:topValueLabel
anchors.centerIn:parent
anchors.horizontalCenterOffset:-Math.sin(topAngleRads)*(dialRadius+lineWidth+font.pixelSize*1.7)
anchors.verticalCenterOffset:Math.cos(topAngleRads)*(dialRadius+lineWidth+font.pixelSize*1.1)
visible:!allowNegative&&topAngle>0
z:4
font.pixelSize:fontSizeSmall
text:toFixed1Zero(topValue)}}
component BaseDialog:Dialog{x:10
y:(parent.height/2-implicitHeight/2)/(placeAtTop?2:1)
implicitWidth:parent.width-20
property real fullHeight:parent.height-20
property bool placeAtTop:false
Material.background:Utility.getAppHexColor("normalBackground")
modal:true
focus:true
closePolicy:Popup.CloseOnEscape
parent:mainItem
Overlay.modal:Rectangle{color:"#AA000000"}}
component StatusText:Item{property var globState
MouseArea{anchors.fill:parent
onClicked:alertsDialog.show()}
states:[State{name:"specialMode"
when:statusTextMode.visible||statusTextAlert.visible
AnchorChanges{target:statusTextState;anchors.top:parent.top;anchors.verticalCenter:undefined;}}]
LText{id:statusTextState
anchors.verticalCenter:parent.verticalCenter
anchors.verticalCenterOffset:statusTextTrail.visible?-0.1*unit:0
width:parent.width
font.pixelSize:(statusTextMode.visible&&statusTextAlert.visible?0.3:globState.pkgStateString.length>=10?0.42:0.55)*unit
font.family:"Exan"
horizontalAlignment:Text.AlignHCenter
verticalAlignment:Text.AlignVCenter
text:globState.pkgStateString}
Glow{property bool red:globState.isError
property bool dark:globState.darkride
property bool blue:globState.pkgState==globState.s_Running
anchors.fill:statusTextState
radius:Math.round((dark?0.2:0.12)*unit)
samples:radius*2+1
spread:red?0.6:(dark?0.7:0.5)
opacity:red||dark||blue?0.8:0.3
color:{if(red){return Utility.getAppHexColor("red");}else if(dark){return Utility.isDarkMode()?Utility.getAppHexColor("black"):Utility.getAppHexColor("disabledText");}else if(blue){return Utility.getAppHexColor("lightAccent");}else{return Utility.getAppHexColor("lightText");}}
source:statusTextState}
Text{id:statusTextMode
anchors.top:statusTextState.bottom
width:parent.width
color:globState.pkgMode==globState.m_Flywheel?Utility.getAppHexColor("lightAccent"):Utility.getAppHexColor("lightText")
font.pixelSize:statusTextAlert.visible?fontSizeSuperSmall:fontSizeSmall
font.family:"Exan"
horizontalAlignment:Text.AlignHCenter
verticalAlignment:Text.AlignVCenter
visible:globState.pkgMode!=globState.m_Normal
text:globState.pkgModeString}
Glow{anchors.fill:statusTextMode
radius:Math.round(0.12*unit)
samples:radius*2+1
opacity:0.3
color:statusTextMode.color
visible:globState.pkgMode!=globState.m_Normal
source:statusTextMode}
Text{id:statusTextAlert
property var alert:alerts.getActiveAlertData(alerts.activeAlertHighlight)
anchors.horizontalCenter:parent.horizontalCenter
anchors.top:statusTextMode.visible?statusTextMode.bottom:statusTextState.bottom
width:parent.width*1.2
color:alerts.severityColors.get(alert.severity)
font.pixelSize:fontSizeSuperSmall
font.family:"Mono"
horizontalAlignment:Text.AlignHCenter
verticalAlignment:Text.AlignVCenter
elide:Text.ElideMiddle
visible:alerts.activeAlertCount>0
text:alert.name}
Glow{anchors.fill:statusTextAlert
radius:Math.round(0.12*unit)
samples:radius*2+1
opacity:0.3
color:statusTextAlert.color
visible:statusTextAlert.visible
source:statusTextAlert}
Text{id:statusTextTrail
property bool trailPersistErr:globState.trailConfigLoaded&&globState.trailHudLive&&(((globState.trailGateMask>>>0)&0x200)!==0)
anchors.top:statusTextState.bottom
anchors.horizontalCenter:parent.horizontalCenter
color:trailPersistErr?Utility.getAppHexColor("red"):Utility.getAppHexColor("disabledText")
font.pixelSize:fontSizeSuperSmall
horizontalAlignment:Text.AlignHCenter
visible:!statusTextMode.visible&&!statusTextAlert.visible&&globState.pkgState!==globState.s_Disconnected&&globState.pkgState!==globState.s_Connecting
text:trailPersistErr?"EEPROM ERR":"Trail Feel"
MouseArea{z:2
anchors.fill:parent
anchors.margins:-0.08*unit
onClicked:{bottomStackTabs.currentIndex=3;}}}}
function locateButton(comp,name){for(var i=0;i<comp.children.length;i++){var child=comp.children[i];if(child.toString().startsWith("Button_QMLTYPE")&&child.text===name){return child;}
var res=locateButton(child,name);if(res){return res;}}
return null;}
Timer{id:onStartupTimer
interval:10
onTriggered:{updateChecker.check();}}
property var customConfigWriteButton:null
Component.onCompleted:{if(typeof confCustomLoader!==typeof undefined){print("Float Out Boy: Hooking custom config Write button...");customConfigWriteButton=locateButton(confCustomLoader.item,"Write");if(customConfigWriteButton){customConfigWriteButton.clicked.connect(packageConfig.configWritten);}else{print("Float Out Boy: Failed to locate Write button.");}}
if(preferences.showWelcomeDialog){welcomeDialog.show();}
onStartupTimer.start();}
Component.onDestruction:{if(typeof confCustomLoader!==typeof undefined){print("Float Out Boy: Unhooking custom config Write button...");if(customConfigWriteButton){customConfigWriteButton.clicked.disconnect(packageConfig.configWritten);}else{print("Float Out Boy: Write button was not set.");}}}
function writeDialogTextFile(fUrl,ext,payload,okMessage){if(!fUrl.toLowerCase().endsWith(ext)){fUrl+=ext;}
var request=new XMLHttpRequest();request.open("PUT",fUrl,false);request.send(payload);if(request.status===0){VescIf.emitStatusMessage(okMessage,true);}else{VescIf.emitStatusMessage("Save failed: %1".arg(request.status),false);}}
TextEdit{id:csvClipboard
visible:false
readOnly:true
wrapMode:TextEdit.NoWrap}
function copyTrailCsvToClipboard(csv,count){csvClipboard.text=csv;csvClipboard.selectAll();csvClipboard.copy();csvClipboard.text="";VescIf.emitStatusMessage("Trail CSV copied (%1 samples)".arg(count),true);}
property var activeTrailUploadXhr:null
property int activeTrailUploadSeq:0
Timer{id:trailCsvUploadTimeout
interval:30000
repeat:false
onTriggered:{if(state.trailCsvUploading&&activeTrailUploadXhr){activeTrailUploadSeq++;var req=activeTrailUploadXhr;activeTrailUploadXhr=null;state.trailCsvUploading=false;try{req.abort();}catch(e){}
state.trailCsvUploadStatus="Upload timed out (buffer kept)";VescIf.emitStatusMessage("CSV upload timed out",false);}}}
function sanitizeTrailUploadField(raw,maxBytes){var cleaned=String(raw||"").replace(/[\x00-\x1F\x7F-\x9F]/g," ").trim();if(!cleaned){return"";}
var out="";var bytes=0;for(var i=0;i<cleaned.length;i++){var code=cleaned.charCodeAt(i);var charLen=1;var stepBytes=1;if(code>=0xD800&&code<=0xDBFF&&i+1<cleaned.length){var next=cleaned.charCodeAt(i+1);if(next>=0xDC00&&next<=0xDFFF){charLen=2;stepBytes=4;}}else if(code>=0x800){stepBytes=3;}else if(code>=0x80){stepBytes=2;}
if(bytes+stepBytes>maxBytes){break;}
out+=cleaned.substr(i,charLen);bytes+=stepBytes;if(charLen===2){i++;}}
return out.trim();}
function uploadTrailCsv(noteText){if(state.trailCsvUploading){return;}
var baseUrl=(persistentData.trailUploadUrl||"").trim();var token=(persistentData.trailUploadToken||"").trim();if(!baseUrl||!token){state.trailCsvUploadStatus="Set upload URL and Bearer token in Setup";csvUploadConfigDialog.show();return;}
if(state.trailCsvRecording){state.stopTrailCsvRecording();}
if(state.trailCsvSampleCount<=0){state.trailCsvUploadStatus="CSV buffer is empty";return;}
var sampleCount=state.trailCsvSampleCount;var uploadGen=state.trailCsvGeneration;var payload=state.buildTrailCsv();if(payload.length>5242880){state.trailCsvUploadStatus="CSV exceeds 5 MiB limit (%1 KB) — buffer kept".arg((payload.length/1024).toFixed(0));VescIf.emitStatusMessage("CSV exceeds 5 MiB upload limit",false);return;}
var params=["source="+encodeURIComponent("trail-feel-qml")];var boardName=sanitizeTrailUploadField(board.getName()||"float-out-boy",64);if(boardName){params.push("board="+encodeURIComponent(boardName));}
if(state.trailSessionInfo&&state.trailSessionInfo.configCrc32!==undefined){params.push("config_crc="+encodeURIComponent(state.formatHexMask(state.trailSessionInfo.configCrc32)));}
var cleanNote=sanitizeTrailUploadField(noteText,256);if(cleanNote){params.push("note="+encodeURIComponent(cleanNote));}
var requestUrl=baseUrl+(baseUrl.indexOf("?")>=0?"&":"?")+params.join("&");var http=new XMLHttpRequest();var seq=++activeTrailUploadSeq;activeTrailUploadXhr=http;state.trailCsvUploading=true;state.trailCsvUploadStatus="Uploading %1 samples (%2 KB)...".arg(sampleCount).arg((payload.length/1024).toFixed(1));trailCsvUploadTimeout.restart();http.open("POST",requestUrl,true);http.setRequestHeader("Authorization","Bearer "+token);http.setRequestHeader("Content-Type","text/csv; charset=utf-8");http.onreadystatechange=function(){if(http.readyState!==XMLHttpRequest.DONE||seq!==activeTrailUploadSeq){return;}
trailCsvUploadTimeout.stop();activeTrailUploadXhr=null;state.trailCsvUploading=false;if(http.status>=200&&http.status<300){var receiptId="";try{var parsed=JSON.parse(http.responseText);if(parsed&&parsed.id){receiptId=String(parsed.id);}}catch(e){}
if(state.trailCsvGeneration===uploadGen){state.clearTrailCsvRecording();}
trailUploadNoteInput.text="";state.trailCsvUploadStatus=receiptId?"Uploaded %1 samples (%2) — buffer cleared".arg(sampleCount).arg(receiptId):"Uploaded %1 samples — buffer cleared".arg(sampleCount);VescIf.emitStatusMessage("CSV uploaded (%1 samples)".arg(sampleCount),true);}else{var errMsg=http.status===0?"Upload failed: connection error (buffer kept)":http.status===401?"Upload failed: 401 unauthorized — check token (buffer kept)":http.status===503?"Upload failed: 503 server not configured (buffer kept)":"Upload failed: HTTP %1 (buffer kept)".arg(http.status);state.trailCsvUploadStatus=errMsg;VescIf.emitStatusMessage(errMsg,false);}};http.send(payload);}
BaseDialog{id:csvUploadConfigDialog
title:"Telemetry Upload Setup"
standardButtons:Dialog.Save|Dialog.Cancel
function show(){trailUploadUrlInput.text=persistentData.trailUploadUrl||"https://rides.cutout.lol/v1/telemetry-csv";trailUploadTokenInput.text=persistentData.trailUploadToken||"";trailUploadShowToken.checked=false;open();}
onAccepted:{var url=(trailUploadUrlInput.text||"").trim();persistentData.trailUploadUrl=url.length>0?url:"https://rides.cutout.lol/v1/telemetry-csv";persistentData.trailUploadToken=(trailUploadTokenInput.text||"").trim();state.trailCsvUploadStatus=persistentData.trailUploadToken.length>0?"Upload settings saved":"Token is empty";VescIf.emitStatusMessage("Telemetry upload settings saved",true);}
ColumnLayout{width:csvUploadConfigDialog.availableWidth
spacing:0.12*unit
LText{Layout.fillWidth:true
text:"Endpoint URL:"}
TextField{id:trailUploadUrlInput
Layout.fillWidth:true
placeholderText:"https://rides.cutout.lol/v1/telemetry-csv"
inputMethodHints:Qt.ImhUrlCharactersOnly|Qt.ImhNoAutoUppercase}
LText{Layout.fillWidth:true
text:"Bearer Token:"}
TextField{id:trailUploadTokenInput
Layout.fillWidth:true
placeholderText:"Paste CUTOUT_TELEMETRY_CSV_TOKEN"
echoMode:trailUploadShowToken.checked?TextInput.Normal:TextInput.Password
inputMethodHints:Qt.ImhNoAutoUppercase|Qt.ImhNoPredictiveText}
RowLayout{Layout.fillWidth:true
CheckBox{id:trailUploadShowToken
text:"Show token"}
Item{Layout.fillWidth:true}
Button{text:"Default URL"
onClicked:{trailUploadUrlInput.text="https://rides.cutout.lol/v1/telemetry-csv";}}}}}
Dl.FileDialog{id:jsonSaveDialog
title:"Choose a file to save"
nameFilters:["JSON (*.json)"]
selectExisting:false
property string jsonData
function show(data){if(!Utility.requestFilePermission()){VescIf.emitMessageDialog("File Permissions","Unable to request file system permission.",false,false);return;}
jsonData=JSON.stringify(data,null,4);open();}
onAccepted:{writeDialogTextFile(fileUrl.toString(),".json",jsonData,"File saved");}}
Dl.FileDialog{id:csvSaveDialog
title:"Save trail telemetry CSV"
nameFilters:["CSV (*.csv)"]
selectExisting:false
property string csvData
function show(data){if(!Utility.requestFilePermission()){VescIf.emitMessageDialog("File Permissions","Unable to request file system permission.",false,false);return;}
csvData=data;open();}
onAccepted:{writeDialogTextFile(fileUrl.toString(),".csv",csvData,"Trail CSV saved");}}
BaseDialog{id:csvExportDialog
title:"Trail Telemetry CSV"
implicitHeight:fullHeight
standardButtons:Dialog.Close
property string csvData:""
property int sampleCount:0
function show(data,count){csvData=data;sampleCount=count;csvTextArea.text=data;open();}
ColumnLayout{width:csvExportDialog.availableWidth
height:csvExportDialog.availableHeight
spacing:0.12*unit
DText{Layout.fillWidth:true
font.pixelSize:fontSizeSmall
text:"%1 samples (%2 KB) — copy directly from the text box or tap Copy All".arg(csvExportDialog.sampleCount).arg((csvExportDialog.csvData.length/1024).toFixed(1))}
RowLayout{Layout.fillWidth:true
Button{text:"Copy All"
Layout.fillWidth:true
enabled:csvExportDialog.csvData.length>0
onClicked:{csvTextArea.selectAll();csvTextArea.copy();VescIf.emitStatusMessage("Trail CSV copied (%1 samples)".arg(csvExportDialog.sampleCount),true);}}
Button{text:"Select All"
Layout.fillWidth:true
enabled:csvExportDialog.csvData.length>0
onClicked:{csvTextArea.forceActiveFocus();csvTextArea.selectAll();}}
Button{text:"Save File"
visible:Qt.platform.os!=="ios"
enabled:csvExportDialog.csvData.length>0
onClicked:{csvSaveDialog.show(csvExportDialog.csvData);}}}
ScrollView{Layout.fillWidth:true
Layout.fillHeight:true
clip:true
TextArea{id:csvTextArea
readOnly:true
selectByMouse:true
persistentSelection:true
font.family:"Mono"
font.pixelSize:fontSizeSmall
wrapMode:TextEdit.NoWrap}}}}
Dl.FileDialog{id:jsonLoadDialog
title:"Choose a file to load"
nameFilters:["JSON (*.json)"]
selectExisting:true
function show(){if(!Utility.requestFilePermission()){VescIf.emitMessageDialog("File Permissions","Unable to request file system permission.",false,false);return;}
applyConfigDialog.open();open();}
onAccepted:{var fUrl=fileUrl.toString();var request=new XMLHttpRequest();request.open("GET",fUrl,false);request.send(null);if(request.status===200){var imported=JSON.parse(request.responseText);var invalid=packageConfig.configValidationErrors(imported);if(invalid.length>0){VescIf.emitStatusMessage("Configuration contains invalid values: "+invalid.join(", "),false);applyConfigDialog.show(imported,false,packageConfig.isTuneConfig(imported));return;}if(!packageConfig.versionCompatible(imported)){applyConfigDialog.close();return;}
applyConfigDialog.show(imported,false,packageConfig.isTuneConfig(imported));}else{VescIf.emitStatusMessage("Opening file failed: %1".arg(request.status),false);}}
onRejected:{applyConfigDialog.close();}}
BaseDialog{id:settingsDialog
implicitHeight:fullHeight
title:"Settings"
standardButtons:Dialog.Close
function show(tab){settingsTabBar.currentIndex=tab||0;open();}
component RightSwitch:RowLayout{Layout.fillWidth:true
property string label
property alias checked:swtch.checked
LText{Layout.fillWidth:true
text:parent.label}
Switch{id:swtch}}
component IntTextField:RowLayout{Layout.fillWidth:true
property string label
property string valueUnit:""
property int value
property int sourceValue
property int minValue:0
property int maxValue:100
LText{Layout.fillWidth:true
text:parent.label}
TextField{id:textField
implicitWidth:50
maximumLength:4
horizontalAlignment:TextInput.AlignRight
inputMethodHints:Qt.ImhDigitsOnly
property string prevText
onTextChanged:{if(text!==""){var number=Number(text);if(number>maxValue){text=prevText;}else if(number<minValue){parent.value=Math.max(number,minValue);}else{parent.value=number;prevText=text;}}}
onActiveFocusChanged:{if(!activeFocus){text=parent.value;}}
Component.onCompleted:{text=parent.sourceValue;prevText=text;}}
LText{text:parent.valueUnit}}
component Heading:LText{Layout.fillWidth:true
Layout.topMargin:10
horizontalAlignment:TextInput.AlignHCenter
font.pointSize:16}
component SubHeading:LText{Layout.fillWidth:true
Layout.topMargin:10
horizontalAlignment:TextInput.AlignHCenter
font.pointSize:14}
component OptionDescription:NText{Layout.fillWidth:true
Layout.leftMargin:20
Layout.rightMargin:20
Layout.topMargin:-7
font.pointSize:11
horizontalAlignment:TextInput.AlignHCenter
wrapMode:Text.WordWrap}
component SetupDescription:NText{Layout.fillWidth:true
horizontalAlignment:TextInput.AlignHCenter
wrapMode:Text.WordWrap}
ColumnLayout{width:settingsDialog.availableWidth
height:parent.height
TabBar{id:settingsTabBar
Layout.fillWidth:true
clip:true
Repeater{model:["Setup","Preferences"]
TabButton{text:modelData}}
background:Rectangle{opacity:1
color:Utility.getAppHexColor("lightBackground");}
onCurrentIndexChanged:{settingsStackLayout.currentIndex=currentIndex;}}
StackLayout{id:settingsStackLayout
Layout.fillWidth:true
Layout.fillHeight:true
clip:true
ScrollView{Layout.fillWidth:true
Layout.fillHeight:true
contentWidth:availableWidth
clip:true
ColumnLayout{anchors.fill:parent
Heading{text:"Disable Package"}
SetupDescription{text:"Before running the motor wizard, you need to disable the package to prevent the two fighting over the motor. After configuring your motor, you can re-enable the package."}
Button{Layout.alignment:Qt.AlignHCenter
text:state.pkgState===state.s_Disabled?"Enable Float Out Boy":"Disable Float Out Boy"
onClicked:{packageConfig.setDisabled(state.pkgState!==state.s_Disabled);}}
Heading{text:"Handtest"}
SetupDescription{text:"After finishing setup, you can turn on the Handtest mode and engage your board by hand to verify that it balances in the correct direction. Motor currents will be limited to a safe level."}
Button{Layout.alignment:Qt.AlignHCenter
enabled:[state.m_Normal,state.m_Handtest].includes(state.pkgMode)
text:state.pkgMode===state.m_Handtest?"Turn Handtest Off":"Turn Handtest On"
onClicked:{commands.sendHandtest(state.pkgMode===state.m_Normal);}}
SetupDescription{visible:state.pkgMode===state.m_Handtest
text:"If your board balances in reverse (shoots off), your Imu Rotation Yaw is off by 180°. If it moves erratically, your Imu Rotation Yaw is likely off by 90°.\nNote: When Handtest is on, any configuration writing is disabled."}
Heading{text:"Backup / Restore"}
SetupDescription{text:"Backups are stored in VESC Tool's internal storage."}
SubHeading{text:"Automatic Board Backup"}
SetupDescription{id:setupAutoBackupDate
font.pointSize:10
horizontalAlignment:TextInput.AlignHCenter
property var backup:null
visible:!!backup
text:backup?Qt.formatDateTime(backup.date):""
Connections{target:tuneManager
function onAutoBackupFinished(backup){setupAutoBackupDate.backup=backup;}}}
Button{Layout.alignment:Qt.AlignHCenter
text:"View"
onClicked:{tuneManager.autoRestore();}}
SubHeading{text:"Board Backup"}
SetupDescription{id:setupIdBackupDate
font.pointSize:10
horizontalAlignment:TextInput.AlignHCenter
property var backup:null
visible:!!backup
text:backup?Qt.formatDateTime(backup.date):""
Connections{target:tuneManager
function onIdBackupFinished(backup){setupIdBackupDate.backup=backup;}}}
RowLayout{Layout.fillWidth:true
Layout.alignment:Qt.AlignHCenter
Button{Layout.alignment:Qt.AlignHCenter
text:"Backup"
onClicked:{tuneManager.idBackup();}}
Button{Layout.alignment:Qt.AlignHCenter
text:"View"
onClicked:{tuneManager.idRestore();}}}
SubHeading{text:"Shared Backup"}
SetupDescription{font.pointSize:10
horizontalAlignment:TextInput.AlignHCenter
visible:!!tuneManager.fullBackup
text:tuneManager.fullBackup?Qt.formatDateTime(tuneManager.fullBackup.date):""}
RowLayout{Layout.fillWidth:true
Layout.alignment:Qt.AlignHCenter
Button{Layout.alignment:Qt.AlignHCenter
text:"Backup"
onClicked:{tuneManager.globalBackup();}}
Button{Layout.alignment:Qt.AlignHCenter
text:"View"
onClicked:{tuneManager.globalRestore();}}}}}
ScrollView{Layout.fillWidth:true
Layout.fillHeight:true
contentWidth:availableWidth
clip:true
ColumnLayout{anchors.fill:parent
IntTextField{label:"Speed dial max"
valueUnit:vescConfig.speedUnit
sourceValue:preferences.speedDialMax
minValue:10
maxValue:200
onValueChanged:{preferences.speedDialMax=value}}
RightSwitch{id:prefShowBattVoltage
checked:true
label:"Show battery voltage"}
RightSwitch{id:prefShowBattVoltagePerCell
label:"Show battery voltage per cell"}
RightSwitch{id:prefBattCurrentLog
checked:true
label:"Use logarithmic scale for battery current bar"}
IntTextField{label:"Temperature warning offset"
valueUnit:"°C"
sourceValue:preferences.tempWarningOffset
onValueChanged:{preferences.tempWarningOffset=value}}
OptionDescription{text:"Motor/Controller temperatures will be highlighted red if above TEMP - OFFSET, where TEMP is your Motor/MOSFET Temp Cutoff Start in Motor config. The package beeps when temperatures cross the TEMP - 3°C threshold and pushback triggers at TEMP - 2°C."}
RightSwitch{id:prefShowWelcomeDialog
checked:true
label:"Show Welcome dialog"}
RightSwitch{id:prefCheckForNewVersions
checked:true
label:"Check for new package versions"}
Button{Layout.alignment:Qt.AlignHCenter
text:"Show Tips && Tricks"
onClicked:{uiHints.reset();uiHintsRect.fill();settingsDialog.close();}}}}}}}
BaseDialog{id:newPackageVersionDialog
parent:ApplicationWindow.overlay
title:"New Package Version"
standardButtons:Dialog.Ok|Dialog.Abort
property string version
function show(newVersion){version=newVersion;standardButton(Dialog.Abort).text="Snooze for one month"
open();}
onRejected:{persistentData.packageUpdateSnooze=Date.now();}
NText{width:newPackageVersionDialog.availableWidth
font.pointSize:12
horizontalAlignment:Text.AlignHCenter
wrapMode:TextEdit.WordWrap
text:"New Float Out Boy package version available: %1\n\nIt's recommended you update it in the Package Store.\n\nYour package configuration will be migrated automatically, no extra steps needed unless mentioned in package description. Having a manual XML or Start Page \"Backup Configs\" backup is still recommended.".arg(newPackageVersionDialog.version)}}
BaseDialog{id:editBoardNameDialog
title:"Set Board Name"
standardButtons:Dialog.Save|Dialog.Cancel
onAccepted:{board.setName(boardNameInput.text);boardNameText.load();}
TextField{id:boardNameInput
width:editBoardNameDialog.availableWidth
maximumLength:30
text:boardNameText.name}}
BaseDialog{id:alertsDialog
title:"Alerts"
standardButtons:Dialog.Close
function show(){alertsDialogListModel.set(alerts.alertsLog);activeAlertsItem.visible=alerts.activeAlertCount>0;open();}
Connections{target:alerts
function onAlertAdded(alert){if(alertsDialog.visible){alertsDialogListModel.add(alert);}}
function onActiveAlertCountChanged(){if(alerts.activeAlertCount>0){activeAlertsItem.visible=true;}}}
ScrollView{anchors.fill:parent
contentWidth:alertsDialog.availableWidth
clip:true
ColumnLayout{anchors.fill:parent
component ErrHeader:NText{Layout.fillWidth:true
font.pixelSize:16
horizontalAlignment:Text.AlignHCenter}
component ErrText:NText{Layout.fillWidth:true
font.pixelSize:12
font.family:"Mono"
color:Utility.getAppHexColor("red")}
component ErrDesc:NText{Layout.fillWidth:true
font.pixelSize:12
horizontalAlignment:Text.AlignHCenter
wrapMode:Text.WordWrap}
ErrHeader{text:"Package Disabled"
visible:state.pkgState===state.s_Disabled}
ErrDesc{text:"Float Out Boy package is disabled. After you're done with board setup, re-enable it."
visible:state.pkgState===state.s_Disabled}
Button{Layout.alignment:Qt.AlignHCenter
text:"Enable Float Out Boy"
visible:state.pkgState===state.s_Disabled
onClicked:{packageConfig.setDisabled(false);}}
ErrHeader{text:"Connection Errors"
visible:state.configLoadingError||state.pkgState===state.s_Disconnected}
ErrText{text:"Float Out Boy Cfg failed to load"
visible:state.configLoadingError}
ErrDesc{text:"Reconnecting to the board usually fixes this. If problem persists, try reinstalling the package."
visible:state.configLoadingError}
ErrText{text:"Package disconnected"
visible:state.pkgState===state.s_Disconnected}
ErrDesc{text:"Package is not responding. May occur temporarily with spotty connection. If board doesn't engage, the package is dead. Restart the board, if problem persists, try reinstalling the package.";visible:state.pkgState===state.s_Disconnected}
Item{id:activeAlertsItem
Layout.fillWidth:true
Column{id:activeAlertsColumn
width:parent.width
property bool resetHeight:true
ErrHeader{width:parent.width
text:"Active Alerts"}
Item{width:parent.width
height:5}
Repeater{model:alerts.activeAlerts
ErrText{property var alert:alerts.getActiveAlertData(modelData)
text:alert.name
color:alerts.severityColors.get(alert.severity)}}
onHeightChanged:{if(resetHeight||!activeAlertsItem.visible||activeAlertsItem.implicitHeight<height){activeAlertsItem.implicitHeight=height;resetHeight=false;}}}
onVisibleChanged:{activeAlertsColumn.resetHeight=true;}}
ErrHeader{text:"Fatal Error"
visible:state.fatalError}
ErrDesc{text:"VESC reported a fault. Be very careful. You should not continue riding before you fix the root cause. "+(alerts.isFatalActive?"The Fault is still active, you need to resolve the fault and then clear the error.":"The package will stay in an error state until you clear the error.")
visible:state.fatalError}
Button{Layout.alignment:Qt.AlignHCenter
text:"Clear Fatal Error"
visible:state.fatalError
enabled:!alerts.isFatalActive
onClicked:{alerts.clearFatalError();}}
ErrHeader{text:"Alert Log"}
Rectangle{color:Utility.getAppHexColor("darkBackground")
Layout.fillWidth:true
Layout.minimumHeight:200
ListView{id:alertsDialogList
anchors.fill:parent
anchors.margins:6
clip:true
model:ListModel{id:alertsDialogListModel
function add(alert){var wasAtEnd=alertsDialogList.atYEnd;var model=Object.assign({},alert);Object.assign(model,alerts.getAlertLogData(alert.id));if(!alert.active){model.name=model.name+" ended";}else{if(alert.id===alerts.alert_fwFault){model.name=model.name+": %1 (%2)".arg(model.text).arg(model.code);}}
append(model);if(wasAtEnd){alertsDialogList.positionViewAtEnd();}}
function set(alertList){clear();for(var alert of alertList.values()){add(alert);}}}
delegate:NText{id:alertRecordText
width:alertsDialogList.width
font.pixelSize:12
font.family:"Mono"
wrapMode:Text.WordWrap
text:"%1: [<font color=\"%2\">%3</font>] <font color=\"%4\">%5</font>".arg(Qt.formatTime(new Date(time),"hh:mm:ss.zzz")).arg(alerts.severityColors.get(severity)).arg(severity).arg(active?Utility.getAppHexColor("lightText"):Utility.getAppHexColor("disabledText")).arg(name)}}}
ErrText{text:"Stop Condition: <font color=\"%1\">%2</font>".arg(Utility.getAppHexColor("lightText")).arg(state.stopConditionString)
visible:state.stopConditionString
color:Utility.getAppHexColor("normalText")}
ErrText{text:"Last Beep Reason: <font color=\"%1\">%2</font>".arg(Utility.getAppHexColor("lightText")).arg(state.beepReasonString)
visible:state.beepReasonString
color:Utility.getAppHexColor("normalText")}}}}
component ConfigDiff:ColumnLayout{id:configDiff
property BaseDialog dialog
property bool isTune:false
property bool isEmpty:diffModel.count===0
property real rowHeight:30
property real valueColumnWidth:60
property real animation:0
property real contentHeight:Math.min(maxHeight,diffView.contentHeight+diffHeader.height+5)
property real autoHeight:animation*contentHeight
property real maxHeight
Behavior on animation{id:animBehavior
NumberAnimation{easing.type:Easing.InOutExpo
duration:400}}
function reset(){animBehavior.enabled=false;diffCheckbox.checked=false;animation=0;animBehavior.enabled=true;}
function showHideDiff(show){if(show){maxHeight=dialog.fullHeight-dialog.height;}
animation=show?1:0;}
function displayValue(item,value){var type=packageConfig.getParamType(item.name);if(!packageConfig.isParamValueValid(item.name,value)){return"[invalid value]";}if(type==="Double"||type==="Int"){return value.toString();}else if(type==="Bool"){return value?"On":"Off";}else if(type==="Enum"){return packageConfig.getEnumNames(item.name)[value];}else if(type==="String"){return value;}else if(type==="Bitfield"){return"[option set]";}
return"[unknown]";}
function setModel(m){var model=diffModel;model.clear();var empty=true;for(var item of m){item.value=displayValue(item,item.value);item.otherValue=displayValue(item,item.otherValue);model.append(item);empty=false;}
if(empty){diffCheckbox.checked=false;}}
CheckBox{id:diffCheckbox
implicitHeight:indicator.height
Layout.leftMargin:-4
visible:!isEmpty
checked:false
onCheckedChanged:{configDiff.showHideDiff(checked);}
contentItem:Item{implicitWidth:checkLabel.implicitWidth+22
implicitHeight:checkLabel.implicitHeight
Label{id:checkLabel
anchors.left:parent.left
anchors.verticalCenter:parent.verticalCenter
anchors.leftMargin:22
text:"Differences (%1)".arg(diffModel.count)
color:Utility.getAppHexColor("lightText")
verticalAlignment:Text.AlignVCenter}}
MouseArea{anchors.fill:parent
onClicked:parent.checked=!parent.checked}
indicator:Item{width:30
height:30
Item{anchors.centerIn:parent
height:18
width:height/2
clip:true
rotation:90*animation
Rectangle{height:parent.height
width:height
x:-parent.width
rotation:45
scale:0.707
color:Utility.getAppHexColor("lightText")}}}}
Item{implicitHeight:configDiff.autoHeight
Layout.fillWidth:true
clip:true
Row{id:diffHeader
anchors.horizontalCenter:parent.horizontalCenter
NText{width:diffView.width-2*valueColumnWidth-10
horizontalAlignment:Text.AlignLeft
verticalAlignment:Text.AlignVCenter
text:"Option"}
NText{width:valueColumnWidth
horizontalAlignment:Text.AlignRight
verticalAlignment:Text.AlignVCenter
text:isTune?"Tune":"Current";}
NText{width:valueColumnWidth
horizontalAlignment:Text.AlignRight
verticalAlignment:Text.AlignVCenter
text:isTune?"Current":"Backup";}}
TableView{id:diffView
anchors.top:diffHeader.bottom
anchors.topMargin:5
height:parent.height-diffHeader.height-5
width:parent.width
clip:true
model:ListModel{id:diffModel}
delegate:Rectangle{color:index%2===0?Utility.getAppHexColor("lightBackground"):Utility.getAppHexColor("normalBackground")
implicitWidth:diffView.width
implicitHeight:rowHeight
Row{id:diffRow
anchors.centerIn:parent
NText{width:diffView.width-2*valueColumnWidth-10
height:rowHeight
horizontalAlignment:Text.AlignLeft
verticalAlignment:Text.AlignVCenter
wrapMode:Text.WordWrap
fontSizeMode:Text.Fit
minimumPointSize:4
text:packageConfig.getDisplayName(name)
color:Utility.getAppHexColor("lightText")}
NText{width:valueColumnWidth
height:rowHeight
horizontalAlignment:Text.AlignRight
verticalAlignment:Text.AlignVCenter
wrapMode:Text.WordWrap
fontSizeMode:Text.Fit
minimumPointSize:4
text:isTune?otherValue:value}
NText{width:valueColumnWidth
height:rowHeight
horizontalAlignment:Text.AlignRight
verticalAlignment:Text.AlignVCenter
wrapMode:Text.WordWrap
fontSizeMode:Text.Fit
minimumPointSize:4
text:isTune?value:otherValue
color:Utility.getAppHexColor("lightAccent")}}}}}
NText{Layout.fillWidth:true
horizontalAlignment:Text.AlignHCenter
visible:isEmpty
text:"There are no differences to your current config."}
Item{Layout.fillWidth:true}}
BaseDialog{id:applyConfigDialog
parent:ApplicationWindow.overlay
title:isTune?"Apply Tune":"Restore Config"
property var config
property bool automatic:false
property bool isTune:false
property var name:config?config.name:"(Unknown)"
property var date:config&&config.date?Qt.formatDateTime(new Date(config.date)):""
property var pkg:config&&config.package?"%1 %2".arg(config.package.name).arg(config.package.version):""
property var description:config&&config.description?config.description:""
property var effectiveConfig:config?(isTune?tuneManager.mergeTuneWithDefaults(config):config):null
property var diff:effectiveConfig?packageConfig.diffConfig(effectiveConfig).differs:[]
property var trailWarnings:config?tuneManager.trailFeelTuneWarnings(config,isTune):[]
property var invalidConfigValues:config?packageConfig.configValidationErrors(config):[]
onDiffChanged:{applyConfigDiff.setModel(diff);Qt.callLater(syncApplyButtonLabel);}
onInvalidConfigValuesChanged:{Qt.callLater(syncApplyButtonLabel);}
onTrailWarningsChanged:{Qt.callLater(syncApplyButtonLabel);}
onIsTuneChanged:{Qt.callLater(syncApplyButtonLabel);}
function syncApplyButtonLabel(){var applyBtn=standardButton(Dialog.Apply);if(applyBtn){applyBtn.text=!applyConfigDiff.isEmpty&&!isTune?"Restore":"Apply";}}
function show(cfg,auto,tune){automatic=!!auto;isTune=!!tune;config=cfg;applyConfigDiff.reset();applyConfigDiff.isTune=isTune;syncApplyButtonLabel();
if(automatic){standardButton(Dialog.Close).text="Keep Defaults";standardButton(Dialog.Discard).text="Skip";}
open();}
footer:DialogButtonBox{standardButtons:(applyConfigDiff.isEmpty||applyConfigDialog.trailWarnings.length>0||applyConfigDialog.invalidConfigValues.length>0?0:Dialog.Apply)|(applyConfigDialog.automatic?Dialog.Discard:0)|Dialog.Close}
onApplied:{if(invalidConfigValues.length>0){VescIf.emitStatusMessage("Configuration contains invalid values: "+invalidConfigValues.join(", "),false);return;}if(trailWarnings.length>0||tuneManager.trailFeelApplyBlocked(config,isTune)){VescIf.emitStatusMessage("Blocked under Trail Feel: tune changes Trail Feel-sensitive settings.",false);return;}packageConfig.applyConfig(effectiveConfig);close();}
onRejected:{if(automatic){packageConfig.writeConfig();}
close();}
onDiscarded:{close();}
ColumnLayout{width:applyConfigDialog.availableWidth
LText{Layout.fillWidth:true
Layout.bottomMargin:16
horizontalAlignment:Text.AlignHCenter
verticalAlignment:Text.AlignVCenter
wrapMode:Text.WordWrap
visible:applyConfigDialog.automatic
text:"Your package config has been reset after installing a new version. Do you want to restore a backup?"}
LText{id:applyConfigName
Layout.fillWidth:true
font.pointSize:14
horizontalAlignment:Text.AlignHCenter
text:applyConfigDialog.name;}
NText{Layout.fillWidth:true
font.pointSize:11
horizontalAlignment:Text.AlignHCenter
visible:!!applyConfigDialog.date
text:applyConfigDialog.date}
NText{Layout.fillWidth:true
font.pointSize:11
horizontalAlignment:Text.AlignHCenter
visible:!!applyConfigDialog.pkg
text:"Stored by: "+applyConfigDialog.pkg}
LText{Layout.fillWidth:true
visible:!!applyConfigDialog.description
text:"Description:"}
LText{Layout.fillWidth:true
font.pointSize:11
horizontalAlignment:Text.AlignHCenter
wrapMode:Text.WordWrap
visible:!!applyConfigDialog.description
text:applyConfigDialog.description}
Rectangle{Layout.fillWidth:true
visible:applyConfigDialog.invalidConfigValues.length>0
implicitHeight:invalidConfigCol.implicitHeight+16
color:"#33FF3B30"
border.color:Utility.getAppHexColor("red")
border.width:1
radius:4
ColumnLayout{id:invalidConfigCol
anchors.fill:parent
anchors.margins:8
spacing:4
LText{Layout.fillWidth:true
font.bold:true
wrapMode:Text.WordWrap
color:Utility.getAppHexColor("red")
text:"This file contains invalid values and cannot be applied."}
NText{Layout.fillWidth:true
wrapMode:Text.WordWrap
color:Utility.getAppHexColor("lightText")
text:"• "+applyConfigDialog.invalidConfigValues.join("\n• ")}}}
Rectangle{Layout.fillWidth:true
visible:applyConfigDialog.trailWarnings.length>0
implicitHeight:trailWarnCol.implicitHeight+16
color:"#33FF6B35"
border.color:Utility.getAppHexColor("orange")
border.width:1
radius:4
ColumnLayout{id:trailWarnCol
anchors.fill:parent
anchors.margins:8
spacing:4
LText{Layout.fillWidth:true
font.bold:true
wrapMode:Text.WordWrap
color:Utility.getAppHexColor("orange")
text:"Blocked under Trail Feel. Remove Trail Feel-sensitive overrides before applying this configuration."}
NText{Layout.fillWidth:true
wrapMode:Text.WordWrap
color:Utility.getAppHexColor("lightText")
text:"• "+applyConfigDialog.trailWarnings.join("\n• ")}}}
ConfigDiff{id:applyConfigDiff
Layout.fillWidth:true
dialog:applyConfigDialog}
LText{Layout.fillWidth:true
Layout.topMargin:16
horizontalAlignment:Text.AlignHCenter
verticalAlignment:Text.AlignVCenter
wrapMode:Text.WordWrap
visible:!applyConfigDiff.isEmpty&&!applyConfigDialog.isTune&&applyConfigDialog.trailWarnings.length===0&&applyConfigDialog.invalidConfigValues.length===0
text:"Restoring this backup will overwrite your current config."}}}
Rectangle{id:welcomeDialog
anchors.fill:parent
z:100
visible:false
color:"#AA000000"
function show(){visible=true;}
Page{title:"Welcome to Float Out Boy"
anchors.centerIn:parent
width:parent.width-20
padding:10
Material.background:Utility.getAppHexColor("normalBackground")
header:Label{text:parent.title
visible:parent.title
font.bold:true
padding:12}
footer:DialogButtonBox{standardButtons:Dialog.Yes|Dialog.No
onAccepted:{welcomeDialog.visible=false;settingsDialog.show(1);}
onRejected:{welcomeDialog.visible=false;}}
ColumnLayout{id:welcomeDialogContent
anchors.fill:parent
LText{id:welcomeMessage
Layout.fillWidth:true
wrapMode:Text.WordWrap
text:"If you haven't configured your board yet, make sure to configure your motor and IMU before you try to ride the board.\n\nTo run the motor wizard, you need to disable the Float Out Boy package first. You can do so in Float Out Boy Settings > Setup, which you can access using the cog button in the top right corner of the main Float Out Boy screen.\n\nAfter the setup, you can safely verify your board balances correctly using the Handtest mode.\n\nTo configure Float Out Boy, you need to set the High and Low Voltage Thresholds in Float Out Boy Cfg > Specs according to your battery voltage. The rest of the configuration options has defaults that should provide you with a well-behaving, rideable board.\n\nHappy shredding!\n\nGo to Settings > Setup now?"}
CheckBox{id:welcomeShowAgain
checked:!preferences.showWelcomeDialog
text:"Don't show again"
onCheckedChanged:{preferences.showWelcomeDialog=!checked}}}}}
Rectangle{id:uiHintsRect
anchors.fill:parent
z:90
visible:uiHintsSwipe.count>0
color:"#CC000000"
SwipeView{id:uiHintsSwipe
anchors.fill:parent
clip:true
property bool seenAll
onCurrentIndexChanged:{if(currentIndex>0){itemAt(currentIndex-1).shown=true;}
if(currentIndex==count-1){seenAll=true;}}
function clear(){for(let i=count-1;i>=0;i--){takeItem(i);}}
function markAllShown(){for(let i=0;i<count;i++){itemAt(i).shown=true;}}}
NText{anchors.horizontalCenter:parent.horizontalCenter
anchors.top:parent.top
anchors.margins:20
font.pixelSize:24
text:"Tips & Tricks"}
PageIndicator{anchors.horizontalCenter:parent.horizontalCenter
anchors.bottom:uiHintsClose.top
anchors.bottomMargin:10
currentIndex:uiHintsSwipe.currentIndex
count:uiHintsSwipe.count}
Button{anchors.bottom:parent.bottom
anchors.bottomMargin:20
anchors.horizontalCenter:parent.horizontalCenter
anchors.horizontalCenterOffset:-parent.width*0.25
visible:!uiHintsSwipe.seenAll
text:"Skip now"
onClicked:{uiHintsSwipe.clear();}}
Button{id:uiHintsClose
anchors.bottom:parent.bottom
anchors.bottomMargin:20
anchors.horizontalCenter:parent.horizontalCenter
anchors.horizontalCenterOffset:uiHintsSwipe.seenAll?0:parent.width*0.25
text:uiHintsSwipe.seenAll?"Close":"Don't show again"
onClicked:{uiHintsSwipe.markAllShown();uiHintsSwipe.clear();}}
function fill(){uiHints.fill(uiHintsSwipe);uiHintsSwipe.seenAll=uiHintsSwipe.currentIndex==uiHintsSwipe.count-1;}
Component.onCompleted:{fill();}}
Popup{id:remoteOverlay
parent:mainItem
width:parent.width
height:parent.height
modal:true
closePolicy:Popup.CloseOnEscape
Overlay.modal:Rectangle{color:"#bb000000"}
property real value:0
background:Item{}
contentItem:Item{Text{anchors.horizontalCenter:parent.horizontalCenter
y:remoteSliderArea.y/2-paintedHeight/2
visible:remoteOverlayTimer.running
font.pixelSize:42
color:Utility.getAppHexColor("normalText")
text:{if(state.pkgState===state.s_Running){return toFixed1Zero(state.rtData["remote.setpoint"])+"°";}
if(state.pkgState===state.s_Ready){return round(Math.abs(state.rtData["speed"])*vescConfig.imperialFactor)+" "+vescConfig.speedUnit;}
return"";}}
Item{id:remoteSliderArea
anchors.centerIn:parent
width:parent.width*0.5
height:Math.min(500,parent.height*0.8)
Rectangle{id:remoteSliderContent
anchors.fill:parent
color:"#22bbbbbb"
visible:false
Rectangle{width:parent.width
color:Utility.getAppHexColor("lightAccent")
opacity:0.5
y:remoteOverlay.value>=0?parent.height/2-height:parent.height/2
height:Math.abs(remoteOverlay.value)*parent.height/2}
Rectangle{anchors.centerIn:parent
width:parent.width
height:2
color:Utility.getAppHexColor("disabledText")}}
Rectangle{id:remoteSliderMask
anchors.fill:parent
radius:10
visible:false}
OpacityMask{anchors.fill:parent
source:remoteSliderContent
maskSource:remoteSliderMask}
MouseArea{anchors.fill:parent
onPressed:function(mouse){remoteOverlay.value=clamp(1-2*mouse.y/height,-1,1);remoteOverlayTimer.running=true;}
onPositionChanged:function(mouse){remoteOverlay.value=clamp(1-2*mouse.y/height,-1,1);}
onReleased:{remoteOverlay.value=0;}}}
CloseToolButton{anchors.top:parent.top
anchors.right:parent.right
onClicked:remoteOverlay.close()}}
Timer{id:remoteOverlayTimer
repeat:true
interval:20
triggeredOnStart:true
onTriggered:{if(remoteOverlay.value===0){running=false;}
commands.sendRemote(remoteOverlay.value);}}
onClosed:value=0}
ColumnLayout{id:root
anchors.fill:parent
anchors.margins:5
ColumnLayout{Layout.fillWidth:true
spacing:0
property real centralMargin:0.08*unit
Rectangle{id:batteryBar
Layout.fillWidth:true
Layout.preferredHeight:0.8*unit
color:Utility.getAppHexColor("lightBackground")
property real voltage:state.rtData["batt_voltage"]
property int value:0
Behavior on voltage{NumberAnimation{easing.type:Easing.OutExpo
duration:200}}
LText{id:batteryBarValue
anchors.centerIn:parent
z:2
font.pixelSize:parent.height*0.7
text:Math.round(parent.value)+"%"}
Rectangle{id:batteryBarFill
width:parent.width*clamp(parent.value/100,0,1)
height:parent.height
z:1
color:Utility.getAppHexColor("lightAccent")}
LText{id:batteryBarVoltageValue
anchors.horizontalCenter:parent.horizontalCenter
anchors.horizontalCenterOffset:-parent.width/4
anchors.baseline:batteryBarValue.baseline
anchors.leftMargin:0.3*unit
z:2
font.pixelSize:fontSizeNormal
text:{var voltageString="";if(preferences.showBattVoltage){voltageString="%1V".arg(toFixed1Zero(parent.voltage));}
if(preferences.showBattVoltagePerCell){if(preferences.showBattVoltage){voltageString+=" / ";}
voltageString+="%1V".arg(toFixed2Zero(parent.voltage/motorConfig.batteryCells));}
return voltageString;}}
Item{id:chargingInfo
anchors.centerIn:parent
anchors.horizontalCenterOffset:parent.width/4
height:parent.height-0.08*unit
width:2*unit
z:2
property real current:0
property real voltage:0
visible:state.charging
LText{anchors.horizontalCenter:parent.horizontalCenter
font.pixelSize:fontSizeSmall
text:"charging"}
LText{anchors.bottom:parent.bottom
width:parent.width/2
font.pixelSize:fontSizeSmall
horizontalAlignment:Text.AlignHCenter
text:"%1A".arg(toFixed1Zero(parent.current))}
LText{anchors.bottom:parent.bottom
anchors.right:parent.right
width:parent.width/2
font.pixelSize:fontSizeSmall
horizontalAlignment:Text.AlignHCenter
text:"%1V".arg(toFixed1Zero(parent.voltage))}}}
RowLayout{id:boardNameRow
Layout.fillWidth:true
Layout.leftMargin:0.25*unit
Layout.rightMargin:0.1*unit
Layout.topMargin:0.06*unit
Layout.bottomMargin:0.06*unit
Text{id:boardNameText
Layout.fillWidth:true
Layout.alignment:Qt.AlignVCenter
property string name
property string nameOrId
color:name?Utility.getAppHexColor("lightText"):Utility.getAppHexColor("normalText")
font.pixelSize:0.45*unit
clip:true
text:nameOrId
function load(){var boardName=board.getName();name=boardName;nameOrId=boardName??board.getId();}
Component.onCompleted:load();}
ToolButton{id:editBoardNameButton
Layout.alignment:Qt.AlignVCenter
Layout.preferredWidth:0.8*unit
Layout.preferredHeight:0.8*unit
size:0.8*unit
iconPath:Path{PathSvg{path:"M 10.59 24 L 17.63 32.42 L 6 35 L 10.59 24 M 10.59 24 L 34.39 4 L 41.49 12.42 L 17.69 32.42 M 4 42 L 46 42"}}
onClicked:{editBoardNameDialog.open();}}
ToolButton{id:settingsButton
Layout.alignment:Qt.AlignVCenter
Layout.preferredWidth:0.8*unit
Layout.preferredHeight:0.8*unit
size:0.8*unit
iconPath:Path{PathSvg{path:"M 14.25 37.81 L 10.59 39.42 A 3 3 0 0 1 6.98 38.47 22.5 22.5 0 0 1 4.32 33.87 A 3 3 0 0 1 5.30 30.27 L 8.53 27.9 A 3.6 3.6 0 0 0 8.53 22.1 L 5.30 19.73 A 3 3 0 0 1 4.32 16.13 A 22.5 22.5 0 0 1 6.98 11.53 A 3 3 0 0 1 10.59 10.58 L 14.25 12.19 A 3.6 3.6 0 0 0 19.28 9.29 L 19.79 5.31 A 3 3 0 0 1 22.35 2.66 A 22.5 22.5 0 0 1 27.65 2.66 A 3 3 0 0 1 30.28 5.31 L 30.72 9.29 A 3.6 3.6 0 0 0 35.75 12.19 L 39.41 10.58 A 3 3 0 0 1 43.02 11.53 A 22.5 22.5 0 0 1 45.67 16.13 A 3 3 0 0 1 44.7 19.73 L 41.47 22.1 A 3.6 3.6 0 0 0 41.47 27.9 L 44.7 30.27 A 3 3 0 0 1 45.68 33.87 A 22.5 22.5 0 0 1 43.02 38.47 A 3 3 0 0 1 39.41 39.42 L 35.75 37.81 A 3.6 3.6 0 0 0 30.72 40.71 L 30.28 44.69 A 3 3 0 0 1 27.65 47.34 A 22.5 22.5 0 0 1 22.35 47.34 A 3 3 0 0 1 19.72 44.69 L 19.28 40.71 A 3.6 3.6 0 0 0 14.25 37.81"}
PathAngleArc{centerX:25;centerY:25;radiusX:6.5;radiusY:6.5;sweepAngle:360;}}
onClicked:{settingsDialog.show();}}}
Item{id:hud
Layout.fillWidth:true
Layout.preferredHeight:hudRight.height
Layout.bottomMargin:parent.centralMargin
Item{id:hudLeft
property var barThicknessSmall:0.14*unit
property var fontSizeBars:fontSizeNormal
width:parent.width/2
height:parent.height
Item{id:speedDialFrame
anchors.horizontalCenter:parent.horizontalCenter
anchors.top:parent.top
anchors.topMargin:-width*0.09
width:parent.width*0.9
height:width
Dial{id:speedDial
anchors.fill:parent
maxValue:preferences.speedDialMax
valueUnit:vescConfig.speedUnit
valueFontSize:width*0.18
lineWidth:0.25*unit
value:Math.abs(state.rtData["speed"])*vescConfig.imperialFactor
property int erpm:Math.abs(state.rtData["erpm"])
property int activeSubMode:preferences.speedSubMode
Behavior on erpm{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
NText{id:speedDialValueErpm
anchors.top:parent.verticalCenter
anchors.horizontalCenter:parent.horizontalCenter
anchors.topMargin:font.pixelSize*1.25
font.pixelSize:fontSizeNormal
text:{if(parent.activeSubMode===1){if(!state.trailLoadKnown){return"--";}return fmtFix(state.trailALoad,2);}if(parent.activeSubMode===2){return state.trailContactHudLive&&state.trailContactValid&&Number.isFinite(state.trailContactNormalLoadG)?fmtFix(state.trailContactNormalLoadG,2)+"g":"--";}return String(parent.erpm);}}
DText{id:speedDialValueErpmLabel
anchors.top:speedDialValueErpm.bottom
anchors.horizontalCenter:parent.horizontalCenter
anchors.topMargin:-font.pixelSize*0.25
font.pixelSize:fontSizeSmall
text:parent.activeSubMode===1?"load m/s²":(parent.activeSubMode===2?"load n_z":"erpm")}
MouseArea{id:speedSubModeTap
anchors.top:parent.verticalCenter
anchors.bottom:parent.bottom
anchors.horizontalCenter:parent.horizontalCenter
width:parent.width*0.7
onClicked:{preferences.speedSubMode=(preferences.speedSubMode+1)%3;}}
Text{id:speedDialWheelslip
anchors.bottom:parent.verticalCenter
anchors.horizontalCenter:parent.horizontalCenter
anchors.bottomMargin:0.5*unit
property string alertText:state.hudContactAlertText
onAlertTextChanged:{if(alertText!==""){text=alertText;color=state.hudContactAlertColor;}}
color:Utility.getAppHexColor("red")
font.family:"Exan"
font.pixelSize:fontSizeSmall
opacity:0
text:"WHEELSLIP"
states:State{name:"shown";when:speedDialWheelslip.alertText!==""
PropertyChanges{target:speedDialWheelslip;opacity:1;}}
transitions:[Transition{to:"shown"
PropertyAnimation{target:speedDialWheelslip;property:"opacity";duration:200;easing.type:Easing.OutExpo;}},Transition{from:"shown"
PropertyAnimation{target:speedDialWheelslip;property:"opacity";duration:1000;easing.type:Easing.OutExpo;}}]}
Glow{anchors.fill:speedDialWheelslip
radius:Math.round(0.09*unit)
samples:2*radius+1
opacity:0.6*speedDialWheelslip.opacity
color:speedDialWheelslip.color
visible:speedDialWheelslip.opacity>0.01
source:speedDialWheelslip}}}
Item{anchors.top:speedDialFrame.bottom
anchors.topMargin:-speedDialFrame.width*0.125
width:parent.width
height:1.8*unit
NText{id:currentDialLabel
anchors.bottom:parent.bottom
width:parent.height
font.pixelSize:fontSizeSmall
horizontalAlignment:Text.AlignHCenter
text:"current"}
Dial{anchors.bottom:currentDialLabel.top
anchors.bottomMargin:-0.15*unit
width:parent.height
height:width
value:state.rtData["current"]
allowNegative:true
minValue:motorConfig.currentMin;maxValue:motorConfig.currentMax;valueUnit:"A"}
NText{id:dutyDialLabel
anchors.bottom:parent.bottom
anchors.right:parent.right
width:parent.height
font.pixelSize:fontSizeSmall
horizontalAlignment:Text.AlignHCenter
text:"duty"}
Dial{anchors.bottom:currentDialLabel.top
anchors.bottomMargin:-0.15*unit
anchors.right:parent.right
width:parent.height
height:width
value:state.rtData["duty_cycle"]*100
secondaryValue:state.trailHudLive&&Number.isFinite(state.trailFocDutyPred)?state.trailFocDutyPred*100:NaN
secondaryColor:Utility.getAppHexColor("orange")
maxValue:100
warnThresholdAbs:80
valueUnit:"%"}
Item{id:consumption
anchors.centerIn:parent
width:unit
height:0.8*unit
readonly property real alpha:0.05;property real value:0;LText{width:parent.width
font.pixelSize:hudLeft.fontSizeBars
horizontalAlignment:Text.AlignHCenter
text:(toFixed1Zero(parent.value))}
DText{width:parent.width
anchors.bottom:parent.bottom
font.pixelSize:fontSizeSmall
horizontalAlignment:Text.AlignHCenter
text:"Wh/%1".arg(vescConfig.distanceUnit)}
function add(v){value=(1.0-alpha)*value+alpha*v;}}}
Item{id:batteryCurrent
property bool showLoadMode:preferences.hudShowLoadBar
property var value:state.rtData["batt_current"]
property real loadValue:state.trailLoadKnown?state.trailALoad:0
property real loadMax:4.0
property real loadConfOpacity:state.trailLoadKnown?0.35+0.65*clamp(state.trailSv,0,1):0.25
property var minValue:preferences.battCurrentLog?-Math.log(-motorConfig.inCurrentMin+1):motorConfig.inCurrentMin
property var maxValue:preferences.battCurrentLog?Math.log(motorConfig.inCurrentMax+1):motorConfig.inCurrentMax
property var positiveWidth:showLoadMode?(loadValue>0?clamp(loadValue/loadMax,0,1):0):(value>0?(preferences.battCurrentLog?Math.log(value+1):value)/maxValue:0)
property var negativeWidth:showLoadMode?(loadValue<0?clamp(-loadValue/loadMax,0,1):0):(value<0?(preferences.battCurrentLog?-Math.log(-value+1):value)/minValue:0)
Behavior on value{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
Behavior on loadValue{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
anchors.bottom:parent.bottom
width:parent.width
NText{id:batteryCurrentLabel
anchors.bottom:parent.bottom
anchors.horizontalCenter:parent.horizontalCenter
font.pixelSize:fontSizeSmall
text:parent.showLoadMode?"terrain load":"battery current"}
Rectangle{id:batteryCurrentBar
anchors.bottom:batteryCurrentLabel.top
anchors.bottomMargin:0.06*unit
anchors.horizontalCenter:parent.horizontalCenter
width:sideWidth*2
height:hudLeft.barThicknessSmall
property var sideWidth:1.5*unit
color:Utility.getAppHexColor("lightBackground")
Rectangle{anchors.bottom:parent.bottom
anchors.horizontalCenter:parent.horizontalCenter
width:1
height:hudLeft.barThicknessSmall*1.2
z:2
color:Utility.getAppHexColor("lightText")}
Rectangle{id:loadDeadbandPosTick
visible:batteryCurrent.showLoadMode&&state.trailLoadDeadband>0
anchors.bottom:parent.bottom
anchors.horizontalCenter:parent.horizontalCenter
anchors.horizontalCenterOffset:clamp(state.trailLoadDeadband/batteryCurrent.loadMax,0,1)*parent.sideWidth
width:1
height:hudLeft.barThicknessSmall*1.15
z:2
opacity:0.75
color:Utility.getAppHexColor("disabledText")}
Rectangle{id:loadDeadbandNegTick
visible:batteryCurrent.showLoadMode&&state.trailLoadDeadband>0
anchors.bottom:parent.bottom
anchors.horizontalCenter:parent.horizontalCenter
anchors.horizontalCenterOffset:-clamp(state.trailLoadDeadband/batteryCurrent.loadMax,0,1)*parent.sideWidth
width:1
height:hudLeft.barThicknessSmall*1.15
z:2
opacity:0.75
color:Utility.getAppHexColor("disabledText")}
Rectangle{anchors.left:parent.horizontalCenter
width:batteryCurrent.positiveWidth*parent.sideWidth
height:hudLeft.barThicknessSmall
z:1
opacity:batteryCurrent.showLoadMode?batteryCurrent.loadConfOpacity:1.0
color:batteryCurrent.showLoadMode?(Math.abs(batteryCurrent.loadValue)>state.trailLoadDeadband?Utility.getAppHexColor("orange"):Utility.getAppHexColor("lightAccent")):Utility.getAppHexColor("lightAccent")}
Rectangle{anchors.right:parent.horizontalCenter
width:batteryCurrent.negativeWidth*parent.sideWidth
height:hudLeft.barThicknessSmall
z:1
opacity:batteryCurrent.showLoadMode?batteryCurrent.loadConfOpacity:1.0
color:Utility.getAppHexColor("green")}}
LText{id:batteryCurrentValue
anchors.bottom:batteryCurrentBar.top
anchors.bottomMargin:0.06*unit
anchors.horizontalCenter:parent.horizontalCenter
font.pixelSize:hudLeft.fontSizeBars
text:parent.showLoadMode?fmtFix(state.trailALoad,2,state.trailLoadKnown):toFixed1Zero(parent.value)}
DText{id:batteryCurrentValueUnit
anchors.left:batteryCurrentValue.right
anchors.baseline:batteryCurrentValue.baseline
anchors.leftMargin:font.pixelSize*0.1
font.pixelSize:fontSizeSmall
text:parent.showLoadMode?(batteryCurrentValue.text==="--"?"":"m/s²"):"A"}
MouseArea{id:hudLoadBarTap
anchors.top:batteryCurrentValue.top
anchors.bottom:batteryCurrentLabel.bottom
anchors.left:parent.left
anchors.right:parent.right
onClicked:{preferences.hudShowLoadBar=!preferences.hudShowLoadBar;}}}}
Item{id:hudRight
anchors.right:parent.right
width:parent.width/2
height:hudRightTop.height+pitch.height+pitch.anchors.topMargin
Item{id:hudRightTop
width:parent.width
height:width*0.4
property real sidePadding:(width-2*height)/4
Item{id:footpad
anchors.left:parent.left
anchors.leftMargin:parent.sidePadding
width:parent.height
height:width
property real leftVoltage:state.rtData["adc_left"]
property real rightVoltage:state.rtData["adc_right"]
property real canvasWidth:width*0.85
property real scale:canvasWidth/footpadPath.width
Path{id:footpadPath
property int width:100
property int height:80
property real aspect:height/width
scale:Qt.size(footpad.scale,footpad.scale)
PathSvg{path:"M 62 2 L 38 2 A 36 15 180 0 0 2 17 L 2 78 L 98 78 L 98 17 A 36 15 0 0 0 62 2 M 50 11 L 50 69"}}
Path{id:footpadLeftSensorPath
scale:Qt.size(footpad.scale,footpad.scale)
PathSvg{path:"M 44 8 L 44 72 L 8 72 L 8 18.4 A 30 10.4 180 0 1 38 8 L 44 8"}}
Path{id:footpadRightSensorPath
scale:Qt.size(footpad.scale,footpad.scale)
PathSvg{path:"M 56 72 L 92 72 L 92 18.4 A 30 10.4 0 0 0 62 8L 56 8 L 56 72"}}
component FpCanvas:Canvas{anchors.horizontalCenter:parent.horizontalCenter
anchors.bottom:footpadLeftAdc.top
anchors.bottomMargin:footpadLeftAdc.font.pixelSize*0.32
width:parent.canvasWidth
height:width*footpadPath.aspect
contextType:"2d"}
component SensorCanvas:FpCanvas{property Path path
property bool on:false
opacity:on?1:0
onOnChanged:requestPaint();Behavior on opacity{NumberAnimation{easing.type:Easing.OutCubic
duration:60}}
onPaint:{var context=getContext("2d");context.reset();context.fillStyle=Utility.getAppHexColor("lightAccent")
context.path=path
context.fill()}}
FpCanvas{id:footpadCanvas
onPaint:{var context=getContext("2d");context.reset();context.strokeStyle=Utility.getAppHexColor("lightText")
context.lineWidth=2
context.path=footpadPath
context.stroke()}}
SensorCanvas{id:leftSensor
path:footpadLeftSensorPath}
Glow{anchors.fill:leftSensor
radius:Math.round(0.08*unit)
samples:radius*2+1
spread:0.6
opacity:leftSensor.opacity*0.4
color:Utility.getAppHexColor("lightAccent")
source:leftSensor}
SensorCanvas{id:rightSensor
path:footpadRightSensorPath}
Glow{anchors.fill:rightSensor
radius:Math.round(0.08*unit)
samples:radius*2+1
spread:0.6
opacity:rightSensor.opacity*0.4
color:Utility.getAppHexColor("lightAccent")
source:rightSensor}
NText{id:footpadLeftAdc
anchors.bottom:parent.bottom
anchors.horizontalCenter:footpadCanvas.horizontalCenter
anchors.horizontalCenterOffset:-footpadCanvas.width/4
font.pixelSize:fontSizeSmall
text:"%1V".arg(toFixed1Zero(parent.leftVoltage))}
NText{id:footpadRightAdc
anchors.bottom:parent.bottom
anchors.horizontalCenter:footpadCanvas.horizontalCenter
anchors.horizontalCenterOffset:footpadCanvas.width/4
font.pixelSize:fontSizeSmall
text:"%1V".arg(toFixed1Zero(parent.rightVoltage))}}
Item{id:roll
anchors.right:parent.right
anchors.rightMargin:parent.sidePadding
width:parent.height
height:width
property real newValue:state.rtData["roll"]
property real preValue:newValue
onNewValueChanged:{if(Math.abs(newValue-preValue)>180){rollEasingBehavior.enabled=false;value+=newValue>0?360:-360;rollEasingBehavior.enabled=true;}
value=newValue;preValue=newValue;}
property real value:newValue
onValueChanged:rollCanvas.requestPaint();Behavior on value{id:rollEasingBehavior
NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
Canvas{id:rollCanvas
anchors.horizontalCenter:parent.horizontalCenter
width:height
height:parent.width-rollText.font.pixelSize*1.1
contextType:"2d"
property real scale:width*0.95/rollPath.width
Path{id:rollPath
property int width:100
property int height:88
scale:Qt.size(rollCanvas.scale,rollCanvas.scale)
PathSvg{path:"M 45.01 -9 L -45.01 -9 A 3 3 0 0 0 -48 -5.75 L -47 6.25 A 3 3 0 0 0 -44.01 9 L 44.01 9 A 3 3 0 0 0 47 6.25 L 48 -5.75 A 3 3 0 0 0 45.01 -9 M -33.54 9 L -33.01 15 A 38.15 15.07 95.62 0 0 -23.54 37.5 A 35 17.39 0 0 0 23.54 37.5 A 38.15 15.07 -95.62 0 0 33.01 15 L 33.54 9 M 33.54 -9 L 33.01 -15 A 38.15 15.07 95.62 0 0 23.54 -37.5 A 35 17.39 0 0 0 -23.54 -37.5 A 38.15 15.07 84.38 0 0 -33.01 -15 L -33.54 -9 M -36 -3 L 36 -3"}}
onPaint:{var context=getContext("2d");context.reset();context.translate(width/2,height/2);context.rotate(Math.PI/180*parent.value);context.path=rollPath;context.lineWidth=2;context.strokeStyle=Utility.getAppHexColor("lightText")
context.stroke();}}
NText{id:rollText
anchors.bottom:parent.bottom
anchors.horizontalCenter:parent.horizontalCenter
font.pixelSize:fontSizeSmall
text:"roll: %1°".arg(toFixed1Zero(parent.value))}}}
Item{id:pitch
anchors.top:hudRightTop.bottom
anchors.topMargin:0.15*unit
width:parent.width
height:width*0.83
property real textWidth:1.4*unit
property real pitchValue:state.rtData["pitch"]
property real balancePitchValue:state.rtData["balance_pitch"]
property real setpointValue:state.rtData["setpoint"]
property real trailGroundOpacity:state.trailLoadKnown?(state.trailContactHudLive&&state.trailContactRegime===2?0.25:0.15+0.55*clamp(state.trailSv,0,1)):0
property real trailAirDrop:state.trailContactHudLive?(state.trailContactRegime===2?10:(state.trailContactRegime===1?5:0)):0
property real runtimeOpacity:0
states:State{name:"running";when:state.pkgState===state.s_Running
PropertyChanges{target:pitch;runtimeOpacity:1;}}
transitions:[Transition{to:"running"
PropertyAnimation{target:pitch;property:"runtimeOpacity";duration:200;easing.type:Easing.OutExpo;}},Transition{from:"running"
PropertyAnimation{target:pitch;property:"runtimeOpacity";duration:2000;easing.type:Easing.OutExpo;}}]
Behavior on pitchValue{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
Behavior on balancePitchValue{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
Behavior on setpointValue{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
Behavior on trailGroundOpacity{NumberAnimation{easing.type:Easing.OutCirc
duration:150}}
Behavior on trailAirDrop{NumberAnimation{easing.type:Easing.OutCirc
duration:100}}
onPitchValueChanged:pitchCanvas.requestPaint()
onBalancePitchValueChanged:pitchCanvas.requestPaint()
onSetpointValueChanged:pitchCanvas.requestPaint()
onTrailGroundOpacityChanged:pitchCanvas.requestPaint()
onTrailAirDropChanged:pitchCanvas.requestPaint()
Canvas{id:pitchCanvas
anchors.centerIn:parent
width:height
height:parent.height
contextType:"2d"
property real scale:width*0.88/pitchBoardPath.width
Path{id:pitchBoardPath
property int width:200
property int height:80
scale:Qt.size(pitchCanvas.scale,pitchCanvas.scale)
PathSvg{path:"M -97.36 -3.15 L -91.65 4.16 A 10 10 0 0 0 -83.77 8 L 83.77 8 A 10 10 0 0 0 91.65 4.16 L 97.36 -3.15 A 3 3 0 0 0 95 -8 L -95 -8 A 3 3 0 0 0 -97.36 -3.15"}}
Path{id:pitchWheelPath
scale:Qt.size(pitchCanvas.scale,pitchCanvas.scale)
PathSvg{path:"M 35.1 8 A 36 36 0 0 1 -35.1 8 M -35.1 -8 A 36 36 0 0 1 35.1 -8 M 18.33 8 A 20 20 0 0 1 -18.33 8 M -18.33 -8 A 20 20 0 0 1 18.33 -8"}}
Path{id:pitchSetpointPath
scale:Qt.size(pitchCanvas.scale,pitchCanvas.scale)
PathSvg{path:"M -86 0 L -43 0 M 43 0 L 86 0"}}
function paintPath(context,paths,rotation,color){context.save();context.translate(width/2,height/2);context.rotate(Math.PI/180*rotation);context.lineWidth=2;context.strokeStyle=Utility.getAppHexColor(color);for(let path of paths){context.path=path;context.stroke();}
context.restore();}
onPaint:{var context=getContext("2d");context.reset()
if(parent.trailGroundOpacity>0.01){context.save();context.translate(width/2,height/2);context.globalAlpha=parent.trailGroundOpacity;context.lineWidth=1.5;context.strokeStyle=Utility.getAppHexColor("lightText");var gy=(39+parent.trailAirDrop)*scale;var gx=82*scale;context.beginPath();context.moveTo(-gx,gy);context.lineTo(gx,gy);context.stroke();context.restore();}
paintPath(context,[pitchBoardPath],parent.balancePitchValue,"lightAccent");paintPath(context,[pitchBoardPath,pitchWheelPath],parent.pitchValue,"lightText");context.globalAlpha=parent.runtimeOpacity;paintPath(context,[pitchSetpointPath],parent.setpointValue,"orange");}}
Text{id:pitchPushbackText
anchors.top:parent.top
anchors.left:parent.left
anchors.leftMargin:0.17*unit
property string satText:state.hudLimiterText
onSatTextChanged:{if(satText){text=satText;if(state.hudLimiterClass==state.sac_Error){color=Utility.getAppHexColor("red");}else if(state.hudLimiterClass==state.sac_Warning){color=Utility.getAppHexColor("orange");}else{color=Utility.getAppHexColor("normalText");}}}
font.pixelSize:fontSizeSmall
opacity:0
states:State{name:"shown";when:pitchPushbackText.satText!=""&&state.pkgState===state.s_Running
PropertyChanges{target:pitchPushbackText;opacity:1;}}
transitions:[Transition{to:"shown"
PropertyAnimation{target:pitchPushbackText;property:"opacity";duration:200;easing.type:Easing.OutExpo;}},Transition{from:"shown"
PropertyAnimation{target:pitchPushbackText;property:"opacity";duration:2000;easing.type:Easing.OutExpo;}}]}
NText{id:pitchPitchLabel
anchors.bottom:parent.bottom
anchors.left:parent.left
width:parent.textWidth
font.pixelSize:fontSizeSmall
horizontalAlignment:Text.AlignHCenter
text:"pitch"}
LText{id:pitchPitchValue
anchors.bottom:pitchPitchLabel.top
width:parent.textWidth
font.pixelSize:fontSizeNormal
horizontalAlignment:Text.AlignHCenter
text:"%1°".arg(toFixed1Zero(parent.pitchValue))}
NText{id:pitchBalancePitchLabel
anchors.bottom:parent.bottom
anchors.right:parent.right
width:parent.textWidth
font.pixelSize:fontSizeSmall
horizontalAlignment:Text.AlignHCenter
text:"balance"}
Text{id:pitchBalancePitchValue
anchors.bottom:pitchBalancePitchLabel.top
anchors.right:parent.right
width:parent.textWidth
color:Utility.getAppHexColor("lightAccent")
font.pixelSize:fontSizeNormal
horizontalAlignment:Text.AlignHCenter
text:"%1°".arg(toFixed1Zero(parent.balancePitchValue))}
NText{id:pitchSetpointLabel
anchors.top:parent.top
anchors.right:parent.right
width:parent.textWidth
font.pixelSize:fontSizeSmall
horizontalAlignment:Text.AlignHCenter
opacity:parent.runtimeOpacity
text:"setpoint"}
Text{id:pitchSetpointValue
anchors.top:pitchSetpointLabel.bottom
anchors.right:parent.right
width:parent.textWidth
color:Utility.getAppHexColor("orange")
font.pixelSize:fontSizeNormal
horizontalAlignment:Text.AlignHCenter
opacity:parent.runtimeOpacity
text:"%1°".arg(toFixed1Zero(parent.setpointValue))}}}}
Item{id:middleRow
property var verticalValueItemWidth:1.7*unit
property var verticalValueItemHeight:0.8*unit
Layout.fillWidth:true
Layout.preferredHeight:1.2*unit
Layout.topMargin:parent.centralMargin
component VerticalValue:Item{height:parent.verticalValueItemHeight
width:parent.verticalValueItemWidth
anchors.verticalCenter:parent.verticalCenter
property string labelText
property string unit:""
property int decimals:1
property real value
property real warningThreshold:0
property string format:"%1"+unit
NText{anchors.bottom:parent.bottom
width:parent.width
font.pixelSize:fontSizeSmall
horizontalAlignment:Text.AlignHCenter
text:labelText}
Text{width:parent.width
color:!!warningThreshold&&value>warningThreshold?Utility.getAppHexColor("red"):Utility.getAppHexColor("lightText")
font.pixelSize:fontSizeNormal
horizontalAlignment:Text.AlignHCenter
text:format.arg(toFixed1Zero(value))}}
VerticalValue{id:motorTemp
labelText:"motor"
unit:"°C"
warningThreshold:motorConfig.tempMotorStart-preferences.tempWarningOffset
value:state.rtData["motor_temp"]}
VerticalValue{anchors.left:motorTemp.right
labelText:"controller"
unit:"°C"
warningThreshold:motorConfig.tempFetStart-preferences.tempWarningOffset
value:state.rtData["mosfet_temp"]}
StatusText{id:statusText
anchors.verticalCenter:parent.verticalCenter
anchors.horizontalCenter:parent.horizontalCenter
width:parent.width-4*parent.verticalValueItemWidth
height:parent.height*0.83
globState:state}
VerticalValue{id:odometer
anchors.right:parent.right
labelText:"life"
decimals:0
unit:vescConfig.distanceUnit}
VerticalValue{id:tachometer
anchors.right:odometer.left
labelText:"trip"
unit:vescConfig.distanceUnit}}}
TabBar{id:bottomStackTabs
Layout.fillWidth:true
clip:true
TabButton{text:"Presets"}
TabButton{text:"Control"}
TabButton{text:"Data"}
TabButton{text:"Trail"}
background:Rectangle{color:Utility.getAppHexColor("lightBackground");}
onCurrentIndexChanged:{bottomStackLayout.currentIndex=currentIndex;}}
StackLayout{id:bottomStackLayout
Layout.fillWidth:true
Layout.fillHeight:true
clip:true
Item{id:presetsPage
Layout.fillWidth:true
Layout.fillHeight:true
ScrollView{anchors.fill:parent
contentWidth:availableWidth
clip:true
Item{width:presetsPage.width
height:Math.max(presetsColumn.implicitHeight+0.30*mainItem.unit,presetsPage.height)
ColumnLayout{id:presetsColumn
anchors.fill:parent
anchors.margins:0.15*mainItem.unit
spacing:0.12*mainItem.unit
RowLayout{Layout.fillWidth:true
LText{font.pixelSize:mainItem.fontSizeBig
text:"Trail Feel"}
DText{visible:trailPresets.livePresetLabel==="Custom"
font.pixelSize:mainItem.fontSizeSmall
text:"(Custom)"}
Item{Layout.fillWidth:true}
DText{font.pixelSize:mainItem.fontSizeSmall
color:mainItem.state.trailConfigWritePending?Utility.getAppHexColor("lightAccent"):(mainItem.state.trailConfigWriteStatus==="Rejected"||mainItem.state.trailConfigWriteStatus==="Write timed out"||mainItem.state.trailConfigWriteStatus==="RAM ok, EEPROM failed"||mainItem.state.trailConfigWriteStatus==="EEPROM save failed (RAM only)"?Utility.getAppHexColor("orange"):Utility.getAppHexColor("disabledText"))
text:mainItem.state.trailConfigWriteStatus}}
GridLayout{Layout.fillWidth:true
Layout.fillHeight:true
rowSpacing:0.14*mainItem.unit
columnSpacing:0.14*mainItem.unit
columns:2
Repeater{model:trailPresets.trailRidePresets
delegate:Button{id:presetButton
required property int index
required property var modelData
property bool isActive:trailPresets.livePresetLabel===modelData.label
Layout.fillWidth:true
Layout.fillHeight:true
Layout.minimumHeight:1.15*mainItem.unit
Layout.columnSpan:(index===trailPresets.trailRidePresets.length-1&&(trailPresets.trailRidePresets.length%2)===1)?2:1
padding:0
leftInset:0
rightInset:0
topInset:0
bottomInset:0
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending&&!mainItem.state.trailConfigWritePending
onClicked:{commands.sendSetTrailConfig(trailPresets.applyPresetToObject(trailPresets.stateConfig(),modelData),false);}
contentItem:Item{implicitWidth:presetCol.implicitWidth+0.2*mainItem.unit
implicitHeight:presetCol.implicitHeight+0.16*mainItem.unit
z:2
ColumnLayout{id:presetCol
anchors.centerIn:parent
width:parent.width-0.2*mainItem.unit
spacing:0.02*mainItem.unit
Text{Layout.fillWidth:true
font.pixelSize:0.42*mainItem.unit
font.bold:presetButton.isActive
horizontalAlignment:Text.AlignHCenter
wrapMode:Text.WordWrap
color:presetButton.isActive?Utility.getAppHexColor("lightAccent"):(presetButton.enabled?Utility.getAppHexColor("lightText"):Utility.getAppHexColor("disabledText"))
text:modelData.label}
Text{Layout.fillWidth:true
font.pixelSize:mainItem.fontSizeSuperSmall
horizontalAlignment:Text.AlignHCenter
wrapMode:Text.WordWrap
color:presetButton.enabled?Utility.getAppHexColor("normalText"):Utility.getAppHexColor("disabledText")
text:modelData.subtitle}}}
background:Rectangle{id:presetBg
z:1
border.color:presetButton.isActive?Utility.getAppHexColor("lightAccent"):(presetButton.enabled?Utility.getAppHexColor("lightText"):Utility.getAppHexColor("disabledText"))
border.width:presetButton.isActive?2:1
radius:4
color:Utility.getAppHexColor("normalBackground")
states:[State{name:"pressed"
when:presetButton.pressed
PropertyChanges{target:presetBg;color:Utility.getAppHexColor("lightestBackground");}}]
transitions:Transition{ColorAnimation{property:"color";duration:200;easing.type:Easing.InOutCirc;}}}
Glow{anchors.fill:presetBg
radius:Math.round(0.2*mainItem.unit)
samples:radius*2+1
opacity:0.3
color:Utility.getAppHexColor("lightAccent")
visible:presetButton.isActive
source:presetBg}}}}
RowLayout{Layout.fillWidth:true
spacing:0.12*mainItem.unit
DText{Layout.fillWidth:true
font.pixelSize:mainItem.fontSizeSuperSmall
wrapMode:Text.WordWrap
text:!mainItem.state.isParked?(mainItem.state.trailTelemetryValid?(mainItem.state.trailSaveReadinessLabels[mainItem.state.trailSaveReadiness]??"Park board to save"):"Park board to save"):(mainItem.state.trailConfigUnsaved?"Unsaved RAM changes":"Saved on board")}
Button{text:"Save"
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending&&!mainItem.state.trailConfigWritePending&&mainItem.state.isParked
highlighted:mainItem.state.trailConfigUnsaved&&mainItem.state.isParked
onClicked:{commands.sendSetTrailConfig(trailPresets.stateConfig(),true);}}}
RowLayout{Layout.fillWidth:true
visible:tuneManager.defaultTuneDiffCount>0
DText{Layout.fillWidth:true
font.pixelSize:mainItem.fontSizeSuperSmall
wrapMode:Text.WordWrap
text:"Package tune differs from default (%1)".arg(tuneManager.defaultTuneDiffCount)}
Button{text:"Reset Default Tune"
onClicked:{applyConfigDialog.show(tuneManager.defaultTuneConfig(),false,true);}}}}}}}
ScrollView{Layout.fillHeight:true
Layout.fillWidth:true
contentWidth:availableWidth
clip:true
Column{anchors.fill:parent
anchors.leftMargin:0.15*unit
anchors.rightMargin:0.15*unit
spacing:0.05*unit
Item{width:parent.width
height:0.1*unit}
LText{anchors.horizontalCenter:parent.horizontalCenter
visible:lights.enabled
font.pixelSize:fontSizeBig
text:"LEDs"}
RowLayout{width:parent.width
visible:lights.enabled
Button{Layout.preferredWidth:3*unit
Layout.alignment:Qt.AlignHCenter
text:lights.on?"LEDs Off":"LEDs On"
onClicked:{commands.sendLightsControl(!lights.on);}}
Button{id:headlightsButton
Layout.minimumWidth:3*unit
Layout.alignment:Qt.AlignHCenter
enabled:lights.on
text:lights.headlightsOn?"Headlights Off":"Headlights On"
onClicked:{commands.sendLightsControl(undefined,!lights.headlightsOn);}}}
LText{anchors.horizontalCenter:parent.horizontalCenter
font.pixelSize:fontSizeBig
text:"Remote"}
Slider{id:remoteSlider
width:parent.width*0.9
anchors.horizontalCenter:parent.horizontalCenter
from:-1
to:1
value:0
onPressedChanged:{if(pressed){remoteTimer.running=true;}}
Timer{id:remoteTimer
running:false
repeat:true
interval:20
triggeredOnStart:true
onTriggered:{if(!remoteSlider.pressed){remoteSlider.value=0;running=false;}
commands.sendRemote(remoteSlider.value);}}}
Button{anchors.horizontalCenter:parent.horizontalCenter
text:"Fullscreen Remote"
onClicked:{remoteOverlay.open();}}
LText{anchors.horizontalCenter:parent.horizontalCenter
font.pixelSize:fontSizeBig
text:"Magic Flywheel"}
LText{width:parent.width
font.pixelSize:fontSizeNormal
wrapMode:Text.WordWrap
text:"Before enabling flywheel mode make sure that your board is nose up and perfectly balanced. To turn it off, you must disengage the board first."}
Button{id:flywheelOnButton
anchors.horizontalCenter:parent.horizontalCenter
enabled:[state.m_Normal,state.m_Flywheel].includes(state.pkgMode)
text:state.pkgMode===state.m_Flywheel?"Off":"On"
onClicked:{commands.sendFlywheel(state.pkgMode===state.m_Normal);}}
Item{width:parent.width
height:0.1*unit}}}
Item{id:dataPage
Layout.fillWidth:true
Layout.fillHeight:true
ScrollView{anchors.fill:parent
contentWidth:availableWidth
clip:true
Column{id:debugColumn
width:parent.width
padding:0.15*unit
spacing:0.10*unit
property bool contactLive:state.trailContactReceived&&state.trailContactAgeMs<=1500
component DebugField:RowLayout{Layout.fillWidth:true
Layout.preferredWidth:1
spacing:0.06*unit
property string label
property string value
NText{font.pixelSize:fontSizeSmall
elide:Text.ElideRight
text:parent.label}
LText{Layout.fillWidth:true
horizontalAlignment:Text.AlignRight
wrapMode:Text.WordWrap
font.family:"Mono"
font.pixelSize:fontSizeSmall
text:parent.value}}
RowLayout{width:parent.width-0.30*unit
LText{font.pixelSize:fontSizeBig
text:"Trail Feel Debug"}
DText{Layout.fillWidth:true
horizontalAlignment:Text.AlignRight
elide:Text.ElideRight
font.pixelSize:fontSizeSmall
text:state.trailObserverStatusText()}}
LText{font.pixelSize:fontSizeSmall
text:"Control & Load"}
GridLayout{width:parent.width-0.30*unit
columns:2
columnSpacing:0.18*unit
rowSpacing:0.06*unit
DebugField{label:"Setpoint";value:state.formatTrailNum(state.trailSetpointActive,2)+"°"}
DebugField{label:"Trail tilt";value:state.formatTrailNum(state.trailThetaLoadActive,2)+"°"}
DebugField{label:"Trail load";value:state.trailLoadKnown?state.formatTrailNum(state.trailALoad,2)+" m/s²":"Unknown"}
DebugField{label:"Grade / drag";value:"Unknown"}
DebugField{label:"IMU / motor samples";value:state.trailHudLive?state.trailImuSeq+" / "+state.trailMainSeq:"--"}
DebugField{label:"Optional current";value:state.trailHudLive?state.formatTrailNum(state.trailOptionalCurrent,2)+" A":"--"}
DebugField{label:"Load conf (s_v)";value:state.formatTrailNum(state.trailSv,2)}
DebugField{label:"PID cmd i_q";value:state.formatTrailNum(state.trailICmdActive,1)+" A"}
DebugField{label:"Meas i_q";value:state.formatTrailNum(state.trailIqMeas,1)+" A"}
DebugField{label:"Pred FOC duty";value:state.trailTelemetryValid&&Number.isFinite(state.trailFocDutyPred)?(state.trailFocDutyPred*100).toFixed(1)+"%":"--"}
DebugField{label:"IMU / motor age";value:state.trailHudLive&&state.trailImuAgeMs>=0?state.trailImuAgeMs+" / "+state.trailMotorSampleAgeMs+" ms":"--"}
DebugField{label:"Slip evidence";value:state.trailHudLive&&(state.trailSourceQuality&64)!==0?"Available":"Unknown"}
DebugField{label:"Auto gain";value:state.trailHudLive&&(state.trailSourceQuality&128)!==0?"Applied":"Inactive"}
DebugField{label:"Telemetry age";value:state.trailTelemetryValid?"%1 ms".arg(state.trailTelemetryAgeMs):"--"}
DebugField{label:"Interval";value:state.trailTelemetryValid?"%1 ticks".arg(state.trailIntervalSamples):"--"}}
LText{font.pixelSize:fontSizeSmall
text:"Kinematics & Gates"}
GridLayout{width:parent.width-0.30*unit
columns:2
columnSpacing:0.18*unit
rowSpacing:0.06*unit
DebugField{label:"Board speed";value:state.formatTrailNum(state.trailVBoard,2)+" m/s"}
DebugField{label:"VESC speed";value:state.formatTrailNum(state.trailVVesc,2)+" m/s"}
DebugField{label:"Meas accel";value:state.formatTrailNum(state.trailAMeasBoard,2)+" m/s²"}
DebugField{label:"Free accel";value:state.formatTrailNum(state.trailAFreeBoard,2)+" m/s²"}
DebugField{label:"IMU slip";value:state.formatTrailUnit((state.trailExpValidMask&0x01)!==0,state.trailSlipImu,2," m/s²")}
DebugField{label:"Accel |f|";value:state.formatTrailUnit((state.trailExpValidMask&0x01)!==0,state.trailAccelNormG,2," g")}
DebugField{label:"World Fz";value:state.formatTrailUnit((state.trailExpValidMask&0x01)!==0,state.trailFzWorld,2," m/s²")}
DebugField{label:"Curvature";value:state.formatTrailUnit((state.trailExpValidMask&0x02)!==0,state.trailCurvatureRate,2," rad/s")}}
GridLayout{width:parent.width-0.30*unit
columns:1
rowSpacing:0.06*unit
DebugField{label:"Gates";value:state.trailTelemetryValid?state.formatTrailFlags(state.trailGateMask,state.trailGateFlagLabels,"None (0x0)"):"--"}
DebugField{label:"Limits";value:state.trailTelemetryValid?state.formatTrailFlags(state.trailLimitMask,state.trailLimitFlagLabels,"None"):"--"}
DebugField{label:"Latched gates";value:state.trailTelemetryValid?state.formatTrailFlags(state.trailLatchedGateMask,state.trailGateFlagLabels,"None (0x0)"):"--"}
DebugField{label:"Latched limits";value:state.trailTelemetryValid?state.formatTrailFlags(state.trailLatchedLimitMask,state.trailLimitFlagLabels,"None"):"--"}}
RowLayout{width:parent.width-0.30*unit
LText{font.pixelSize:fontSizeSmall
text:"Contact Observer"}
DText{Layout.fillWidth:true
horizontalAlignment:Text.AlignRight
elide:Text.ElideRight
font.pixelSize:fontSizeSmall
text:debugColumn.contactLive?"Live · %1 ticks · rst %2".arg(state.trailContactSamples).arg(state.trailContactResetGen):state.trailContactReceived?"Stale":"Waiting"}}
GridLayout{width:parent.width-0.30*unit
columns:2
columnSpacing:0.18*unit
rowSpacing:0.06*unit
DebugField{label:"Regime";value:debugColumn.contactLive?state.contactRegimeLabel(state.trailContactRegime):"--"}
DebugField{label:"Contact valid";value:debugColumn.contactLive?(state.trailContactValid?"Yes":"No"):"--"}
DebugField{label:"Normal n_z";value:fmtFix(state.trailContactNormalLoadG,2,debugColumn.contactLive&&state.trailContactValid)+(debugColumn.contactLive&&state.trailContactValid&&Number.isFinite(state.trailContactNormalLoadG)?" g":"")}
DebugField{label:"Traction min";value:fmtFix(state.trailContactTractionMin,2,debugColumn.contactLive)}
DebugField{label:"Runaway max";value:fmtFix(state.trailContactRunawaySpinMax,2,debugColumn.contactLive)}
DebugField{label:"Obstacle max";value:fmtFix(state.trailContactObstacleMax,2,debugColumn.contactLive)}
DebugField{label:"Obs memory";value:fmtFix(state.trailContactObstacleMem,2,debugColumn.contactLive&&state.trailContactValid)}
DebugField{label:"Admit excess";value:fmtFix(state.trailContactAdmitExcessMax,2,debugColumn.contactLive)+(debugColumn.contactLive&&Number.isFinite(state.trailContactAdmitExcessMax)?" m/s²":"")}
DebugField{label:"Slip med max";value:fmtFix(state.trailContactSlipMedMax,2,debugColumn.contactLive)+(debugColumn.contactLive&&Number.isFinite(state.trailContactSlipMedMax)?" m/s²":"")}
DebugField{label:"Aid trust";value:fmtFix(state.trailContactAidTrust,2,debugColumn.contactLive&&state.trailContactValid)}
DebugField{label:"Mass ratio";value:fmtFix(state.trailContactMassRatio,2,debugColumn.contactLive&&state.trailContactValid)}
DebugField{label:"Ep S/A/O(>=80)";value:debugColumn.contactLive?"%1/%2/%3(%4)".arg(state.trailContactSpinEpisodes).arg(state.trailContactAirEpisodes).arg(state.trailContactObsEpisodes).arg(state.trailContactObsGe80Episodes):"--"}
DebugField{label:"Obs max ms";value:debugColumn.contactLive?"%1 ms".arg(state.trailContactObsMaxMs):"--"}
DebugField{label:"Spin max ms";value:debugColumn.contactLive?"%1 ms".arg(state.trailContactSpinMaxMs):"--"}}
GridLayout{width:parent.width-0.30*unit
columns:1
rowSpacing:0.06*unit
DebugField{label:"Contact flags";value:debugColumn.contactLive?"%1 (%2)".arg(state.contactFlagLabels(state.trailContactFlags)).arg(state.formatHexMask16(state.trailContactFlags)):"--"}
DebugField{label:"Contact latched";value:debugColumn.contactLive?"%1 (%2)".arg(state.contactFlagLabels(state.trailContactLatchedFlags)).arg(state.formatHexMask16(state.trailContactLatchedFlags)):"--"}}
LText{font.pixelSize:fontSizeSmall
text:"AHRS & Plant ID"}
GridLayout{width:parent.width-0.30*unit
columns:2
columnSpacing:0.18*unit
rowSpacing:0.06*unit
DebugField{label:"Aided pitch";value:state.formatTrailUnit((state.trailExpValidMask&0x04)!==0,state.trailPitchAided,2,"°")}
DebugField{label:"Aided roll";value:state.formatTrailUnit((state.trailExpValidMask&0x04)!==0,state.trailRollAided,2,"°")}
DebugField{label:"Unaided pitch";value:state.formatTrailUnit((state.trailExpValidMask&0x04)!==0,state.trailPitchUnaided,2,"°")}
DebugField{label:"Unaided roll";value:state.formatTrailUnit((state.trailExpValidMask&0x04)!==0,state.trailRollUnaided,2,"°")}
DebugField{label:"Learned mass";value:state.trailTelemetryValid&&state.trailRlsValid&&state.trailLearnedMassKg>0?"%1 kg".arg(Math.round(state.trailLearnedMassKg*2)/2):"--"}
DebugField{label:"RLS k_a";value:state.formatTrailUnit(state.trailRlsValid,state.trailRlsKaEst,4,"")}
DebugField{label:"RLS a_rr";value:state.formatTrailUnit(state.trailRlsValid,state.trailRlsArrEst,3," m/s²")}
DebugField{label:"Est R_pack";value:state.formatTrailUnit((state.trailExpValidMask&0x20)!==0,state.trailRPackOhm,3," Ω")}
DebugField{label:"Est R_s";value:state.formatTrailUnit((state.trailExpValidMask&0x40)!==0,state.trailRSEstOhm,3," Ω")}}
GridLayout{width:parent.width-0.30*unit
columns:1
rowSpacing:0.06*unit
DebugField{label:"Active modules";value:state.trailTelemetryValid?state.formatTrailFlags(state.trailExpValidMask,state.trailExpFlagLabels,"None"):"--"}}}}}
Item{id:trailPage
Layout.fillWidth:true
Layout.fillHeight:true
property bool draftGainsEnable:true
property bool draftSpinupCap:false
property bool draftAirborneCap:false
property bool draftEarlyHv:false
property bool draftAidedAhrs:false
property bool draftSlipTc:false
property bool draftAutoCalibrateKa:false
property real draftMassKg:85.0
property real draftLoadGainUp:0.8
property real draftLoadGainDown:0.8
property real draftLoadBumpGain:0.0
property real draftLoadVelocityDamping:0.0
property real draftLoadDeadband:0.35
property real draftThetaMaxUpDeg:3.0
property real draftThetaMaxDownDeg:3.0
property real draftThetaLoadRate:12.0
property real draftThetaLoadReleaseRate:15.0
property real draftThetaLoadReversalBoost:1.0
property real draftLoadSpeedBoost:0.0
property real draftLoadSteepRamp:0.0
property real draftMinSpeedMS:0.8
property real draftObserverTauS:0.12
property real draftFfLoadGain:0.0
property real draftFfHitGain:0.25
property real draftFfSlewAPerS:250.0
property real draftHvMarginV:2.0
property real draftThetaBrakeMaxDeg:0.5
property real draftBrakeIDeadbandA:3.0
property real trailDraftBrakeIRefA:30.0
property real draftBrakeKDescent:0.4
property real draftBrakeDescentFloor:0.25
property real draftTurnKDegPerG:4.0
property real draftTurnCMaxG:0.8
property real draftTurnAttenUp:0.4
property real draftTurnAttenDown:0.2
property real draftTurnFfDerateGain:0.6
property real draftGainSchedDeltaP:0.25
property real draftGainSchedDeltaR:0.20
property real draftGainSchedDeltaI:0.20
property real draftGainSchedTauS:0.30
property real draftAntiWindupGain:4.0
property real draftAidedAhrsStrength:1.0
property real draftSlipTcThreshold:0.9
property real draftSlipTcDerate:0.5
property bool draftAdvancedTerrainOpen:false
Connections{target:mainItem.state
function onTrailConfigSynced(){var s=mainItem.state;trailPage.draftGainsEnable=s.trailGainsEnable;trailPage.draftSpinupCap=s.trailSpinupCapEnable;trailPage.draftAirborneCap=s.trailAirborneCapEnable;trailPage.draftEarlyHv=s.trailEarlyHvEnable;trailPage.draftAidedAhrs=s.trailAidedAhrsEnable;trailPage.draftSlipTc=s.trailSlipTcEnable;trailPage.draftAutoCalibrateKa=s.trailAutoCalibrateKaEnable;trailPage.draftMassKg=s.trailMassKg;trailPage.draftLoadGainUp=s.trailLoadGainUp;trailPage.draftLoadGainDown=s.trailLoadGainDown;trailPage.draftLoadBumpGain=s.trailLoadBumpGain;trailPage.draftLoadVelocityDamping=s.trailLoadVelocityDamping;trailPage.draftLoadDeadband=s.trailLoadDeadband;trailPage.draftThetaMaxUpDeg=s.trailThetaMaxUpDeg;trailPage.draftThetaMaxDownDeg=s.trailThetaMaxDownDeg;trailPage.draftThetaLoadRate=s.trailThetaLoadRate;trailPage.draftThetaLoadReleaseRate=s.trailThetaLoadReleaseRate;trailPage.draftThetaLoadReversalBoost=s.trailThetaLoadReversalBoost;trailPage.draftLoadSpeedBoost=s.trailLoadSpeedBoost;trailPage.draftLoadSteepRamp=s.trailLoadSteepRamp;trailPage.draftMinSpeedMS=s.trailMinSpeedMS;trailPage.draftObserverTauS=s.trailObserverTauS;trailPage.draftFfLoadGain=s.trailFfLoadGain;trailPage.draftFfHitGain=s.trailFfHitGain;trailPage.draftFfSlewAPerS=s.trailFfSlewAPerS;trailPage.draftHvMarginV=s.trailHvMarginV;trailPage.draftThetaBrakeMaxDeg=s.trailThetaBrakeMaxDeg;trailPage.draftBrakeIDeadbandA=s.trailBrakeIDeadbandA;trailPage.trailDraftBrakeIRefA=s.trailBrakeIRefA;trailPage.draftBrakeKDescent=s.trailBrakeKDescent;trailPage.draftBrakeDescentFloor=s.trailBrakeDescentFloor;trailPage.draftTurnKDegPerG=s.trailTurnKDegPerG;trailPage.draftTurnCMaxG=s.trailTurnCMaxG;trailPage.draftTurnAttenUp=s.trailTurnAttenUp;trailPage.draftTurnAttenDown=s.trailTurnAttenDown;trailPage.draftTurnFfDerateGain=s.trailTurnFfDerateGain;trailPage.draftGainSchedDeltaP=s.trailGainSchedDeltaP;trailPage.draftGainSchedDeltaR=s.trailGainSchedDeltaR;trailPage.draftGainSchedDeltaI=s.trailGainSchedDeltaI;trailPage.draftGainSchedTauS=s.trailGainSchedTauS;trailPage.draftAntiWindupGain=s.trailAntiWindupGain;trailPage.draftAidedAhrsStrength=s.trailAidedAhrsStrength;trailPage.draftSlipTcThreshold=s.trailSlipTcThreshold;trailPage.draftSlipTcDerate=s.trailSlipTcDerate;}}
ScrollView{anchors.fill:parent
contentWidth:availableWidth
clip:true
Column{width:trailPage.width
padding:0.2*mainItem.unit
spacing:0.12*mainItem.unit
RowLayout{width:parent.width-0.4*mainItem.unit
LText{font.pixelSize:mainItem.fontSizeBig
text:"Trail Feel"}
Item{Layout.fillWidth:true}
DText{font.pixelSize:mainItem.fontSizeSmall
text:mainItem.state.trailConfigWriteStatus}}
RowLayout{width:parent.width-0.4*unit
LText{Layout.fillWidth:true
font.pixelSize:fontSizeNormal
text:"Gain Scheduling"}
Switch{id:trailGainsSwitch
enabled:state.trailConfigLoaded&&!state.trailConfigPending
checked:trailPage.draftGainsEnable
onToggled:{trailPage.draftGainsEnable=checked;}}}
RowLayout{width:parent.width-0.4*unit
LText{Layout.fillWidth:true
font.pixelSize:fontSizeNormal
text:"Auto-Calibrate Mass"}
Switch{id:trailAutoCalKaSwitch
enabled:state.trailConfigLoaded&&!state.trailConfigPending
checked:trailPage.draftAutoCalibrateKa
onToggled:{trailPage.draftAutoCalibrateKa=checked;}}}
RowLayout{width:parent.width-0.4*unit
NText{Layout.preferredWidth:2.6*unit
text:"Mass: %1 kg".arg(toFixed1Zero(trailPage.draftMassKg))}
Slider{Layout.fillWidth:true
enabled:state.trailConfigLoaded&&!state.trailConfigPending
from:40.0
to:160.0
stepSize:1.0
value:trailPage.draftMassKg
onMoved:{trailPage.draftMassKg=value;}}}
LText{width:parent.width-0.4*mainItem.unit
font.pixelSize:mainItem.fontSizeSmall
wrapMode:Text.WordWrap
text:"Optional total rider + board mass hint; auto-calibration learns from straight riding."}
RowLayout{width:parent.width-0.4*mainItem.unit
Button{text:"Light"
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
onClicked:{trailPage.draftMassKg=60.0;}}
Button{text:"Medium"
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
onClicked:{trailPage.draftMassKg=85.0;}}
Button{text:"Heavy"
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
onClicked:{trailPage.draftMassKg=110.0;}}}
RowLayout{width:parent.width-0.4*unit
visible:state.trailAutoCalibrateKaEnable||state.trailRlsValid
DText{Layout.fillWidth:true
font.pixelSize:fontSizeSmall
text:state.trailRlsValid&&state.trailLearnedMassKg>0?"Learned: %1 kg (k_a=%2)".arg(toFixed1Zero(state.trailLearnedMassKg)).arg(state.trailRlsKaEst.toFixed(4)):"Auto-cal learning on straights..."}
Button{text:"Use Learned"
visible:mainItem.state.trailRlsValid&&mainItem.state.trailLearnedMassKg>=40.0&&mainItem.state.trailLearnedMassKg<=160.0
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
onClicked:{trailPage.draftMassKg=Math.round(mainItem.state.trailLearnedMassKg*2)/2;}}}
RowLayout{width:parent.width-0.4*unit
LText{Layout.fillWidth:true
font.pixelSize:fontSizeNormal
text:"Aided AHRS"}
Switch{id:trailAidedAhrsSwitch
enabled:state.trailConfigLoaded&&!state.trailConfigPending
checked:trailPage.draftAidedAhrs
onToggled:{trailPage.draftAidedAhrs=checked;}}}
RowLayout{width:parent.width-0.4*unit
NText{Layout.preferredWidth:2.6*unit
text:"AHRS aid: %1%".arg(Math.round(trailPage.draftAidedAhrsStrength*100))}
Slider{Layout.fillWidth:true
enabled:state.trailConfigLoaded&&!state.trailConfigPending&&trailPage.draftAidedAhrs
from:0.0
to:1.0
stepSize:0.05
value:trailPage.draftAidedAhrsStrength
onMoved:{trailPage.draftAidedAhrsStrength=value;}}}
RowLayout{width:parent.width-0.4*unit
LText{Layout.fillWidth:true
font.pixelSize:fontSizeNormal
text:"Slip Traction Ctrl"}
Switch{id:trailSlipTcSwitch
enabled:state.trailConfigLoaded&&!state.trailConfigPending
checked:trailPage.draftSlipTc
onToggled:{trailPage.draftSlipTc=checked;}}}
RowLayout{width:parent.width-0.4*unit
NText{Layout.preferredWidth:2.6*unit
text:"Slip thresh: %1".arg(toFixed2Zero(trailPage.draftSlipTcThreshold))}
Slider{Layout.fillWidth:true
enabled:state.trailConfigLoaded&&!state.trailConfigPending&&trailPage.draftSlipTc
from:0.3
to:4.0
stepSize:0.1
value:trailPage.draftSlipTcThreshold
onMoved:{trailPage.draftSlipTcThreshold=value;}}}
RowLayout{width:parent.width-0.4*unit
NText{Layout.preferredWidth:2.6*unit
text:"Slip derate: %1%".arg(Math.round(trailPage.draftSlipTcDerate*100))}
Slider{Layout.fillWidth:true
enabled:state.trailConfigLoaded&&!state.trailConfigPending&&trailPage.draftSlipTc
from:0.0
to:0.8
stepSize:0.05
value:trailPage.draftSlipTcDerate
onMoved:{trailPage.draftSlipTcDerate=value;}}}
RowLayout{width:parent.width-0.4*unit
LText{Layout.fillWidth:true
font.pixelSize:fontSizeNormal
text:"Spinup Cap"}
Switch{id:trailSpinupCapSwitch
enabled:state.trailConfigLoaded&&!state.trailConfigPending
checked:trailPage.draftSpinupCap
onToggled:{trailPage.draftSpinupCap=checked;}}}
RowLayout{width:parent.width-0.4*unit
LText{Layout.fillWidth:true
font.pixelSize:fontSizeNormal
text:"Airborne Cap"}
Switch{id:trailAirborneCapSwitch
enabled:state.trailConfigLoaded&&!state.trailConfigPending
checked:trailPage.draftAirborneCap
onToggled:{trailPage.draftAirborneCap=checked;}}}
RowLayout{width:parent.width-0.4*unit
LText{Layout.fillWidth:true
font.pixelSize:fontSizeNormal
text:"Early HV Pushback"}
Switch{id:trailEarlyHvSwitch
enabled:state.trailConfigLoaded&&!state.trailConfigPending
checked:trailPage.draftEarlyHv
onToggled:{trailPage.draftEarlyHv=checked;}}}
RowLayout{width:parent.width-0.4*unit
NText{Layout.preferredWidth:2.6*unit
text:"HV margin: %1 V".arg(toFixed1Zero(trailPage.draftHvMarginV))}
Slider{Layout.fillWidth:true
enabled:state.trailConfigLoaded&&!state.trailConfigPending&&trailPage.draftEarlyHv
from:0.0
to:10.0
stepSize:0.5
value:trailPage.draftHvMarginV
onMoved:{trailPage.draftHvMarginV=value;}}}
RowLayout{width:parent.width-0.4*mainItem.unit
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Uphill Lift: %1".arg(mainItem.toFixed2Zero(trailPage.draftLoadGainUp))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:0.0
to:6.0
stepSize:0.05
value:trailPage.draftLoadGainUp
onMoved:{trailPage.draftLoadGainUp=value;}}}
RowLayout{width:parent.width-0.4*mainItem.unit
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Downhill Tilt: %1".arg(mainItem.toFixed2Zero(trailPage.draftLoadGainDown))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:0.0
to:6.0
stepSize:0.05
value:trailPage.draftLoadGainDown
onMoved:{trailPage.draftLoadGainDown=value;}}}
RowLayout{width:parent.width-0.4*mainItem.unit
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Bump Punch: %1".arg(mainItem.toFixed2Zero(trailPage.draftLoadBumpGain))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:0.0
to:6.0
stepSize:0.05
value:trailPage.draftLoadBumpGain
onMoved:{trailPage.draftLoadBumpGain=value;}}}
RowLayout{width:parent.width-0.4*mainItem.unit
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Max Uphill Tilt: %1°".arg(mainItem.toFixed1Zero(trailPage.draftThetaMaxUpDeg))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:0.0
to:15.0
stepSize:0.25
value:trailPage.draftThetaMaxUpDeg
onMoved:{trailPage.draftThetaMaxUpDeg=value;}}}
Button{width:parent.width-0.4*mainItem.unit
text:(trailPage.draftAdvancedTerrainOpen?"▼ ":"▶ ")+"Advanced Terrain Shaping"
onClicked:{trailPage.draftAdvancedTerrainOpen=!trailPage.draftAdvancedTerrainOpen;}}
Column{width:parent.width-0.4*mainItem.unit
spacing:0.12*mainItem.unit
visible:trailPage.draftAdvancedTerrainOpen
RowLayout{width:parent.width
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Max Downhill Tilt: %1°".arg(mainItem.toFixed1Zero(trailPage.draftThetaMaxDownDeg))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:0.0
to:15.0
stepSize:0.25
value:trailPage.draftThetaMaxDownDeg
onMoved:{trailPage.draftThetaMaxDownDeg=value;}}}
RowLayout{width:parent.width
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Lift Speed: %1°/s".arg(mainItem.toFixed1Zero(trailPage.draftThetaLoadRate))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:1.0
to:60.0
stepSize:1.0
value:trailPage.draftThetaLoadRate
onMoved:{trailPage.draftThetaLoadRate=value;}}}
RowLayout{width:parent.width
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Return Speed: %1°/s".arg(mainItem.toFixed1Zero(trailPage.draftThetaLoadReleaseRate))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:1.0
to:60.0
stepSize:1.0
value:trailPage.draftThetaLoadReleaseRate
onMoved:{trailPage.draftThetaLoadReleaseRate=value;}}}
RowLayout{width:parent.width
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Load Reversal Boost: %1x".arg(mainItem.toFixed2Zero(trailPage.draftThetaLoadReversalBoost))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:1.0
to:4.0
stepSize:0.05
value:trailPage.draftThetaLoadReversalBoost
onMoved:{trailPage.draftThetaLoadReversalBoost=value;}}}
RowLayout{width:parent.width
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"High-Speed Boost: %1%".arg(Math.round(trailPage.draftLoadSpeedBoost*100))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:-0.5
to:1.0
stepSize:0.05
value:trailPage.draftLoadSpeedBoost
onMoved:{trailPage.draftLoadSpeedBoost=value;}}}
RowLayout{width:parent.width
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Steep-Climb Extra: %1%".arg(Math.round(trailPage.draftLoadSteepRamp*100))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:0.0
to:1.0
stepSize:0.05
value:trailPage.draftLoadSteepRamp
onMoved:{trailPage.draftLoadSteepRamp=value;}}}
RowLayout{width:parent.width
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Flat-Ground Deadzone: %1 (~%2°)".arg(mainItem.toFixed2Zero(trailPage.draftLoadDeadband)).arg(mainItem.toFixed1Zero(Math.asin(mainItem.clamp(trailPage.draftLoadDeadband/9.80665,0.0,1.0))*180.0/Math.PI))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:0.0
to:2.0
stepSize:0.05
value:trailPage.draftLoadDeadband
onMoved:{trailPage.draftLoadDeadband=value;}}}
RowLayout{width:parent.width
NText{Layout.preferredWidth:2.6*mainItem.unit
text:"Terrain Smoothing: %1 s".arg(mainItem.toFixed2Zero(trailPage.draftObserverTauS))}
Slider{Layout.fillWidth:true
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending
from:0.02
to:1.0
stepSize:0.02
value:trailPage.draftObserverTauS
onMoved:{trailPage.draftObserverTauS=value;}}}}
RowLayout{width:parent.width-0.4*unit
NText{Layout.preferredWidth:2.6*unit
text:"Load FF: %1".arg(toFixed2Zero(trailPage.draftFfLoadGain))}
Slider{Layout.fillWidth:true
enabled:state.trailConfigLoaded&&!state.trailConfigPending
from:0.0
to:0.55
stepSize:0.05
value:trailPage.draftFfLoadGain
onMoved:{trailPage.draftFfLoadGain=value;if(trailPage.draftFfLoadGain+trailPage.draftFfHitGain>0.55){trailPage.draftFfHitGain=Math.max(0.0,Math.round((0.55-trailPage.draftFfLoadGain)*20)/20);}}}}
RowLayout{width:parent.width-0.4*unit
NText{Layout.preferredWidth:2.6*unit
text:"Bump FF: %1".arg(toFixed2Zero(trailPage.draftFfHitGain))}
Slider{Layout.fillWidth:true
enabled:state.trailConfigLoaded&&!state.trailConfigPending
from:0.0
to:0.55
stepSize:0.05
value:trailPage.draftFfHitGain
onMoved:{trailPage.draftFfHitGain=value;if(trailPage.draftFfLoadGain+trailPage.draftFfHitGain>0.55){trailPage.draftFfLoadGain=Math.max(0.0,Math.round((0.55-trailPage.draftFfHitGain)*20)/20);}}}}
RowLayout{width:parent.width-0.4*unit
Button{text:"Read"
enabled:mainItem.state.commsState===mainItem.state.comms_Initialized&&!mainItem.state.trailConfigWritePending
onClicked:{if(mainItem.state.trailConfigWritePending){return;}mainItem.state.trailExpectedWriteCrc=-1;commands.sendGetTrailConfig();}}
Button{text:"Apply"
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending&&!mainItem.state.trailConfigWritePending
onClicked:{commands.sendSetTrailConfig(trailPresets.draftConfig(),false);}}
Button{text:"Save"
enabled:mainItem.state.trailConfigLoaded&&!mainItem.state.trailConfigPending&&!mainItem.state.trailConfigWritePending&&mainItem.state.isParked
highlighted:mainItem.state.trailConfigUnsaved&&mainItem.state.isParked
onClicked:{commands.sendSetTrailConfig(trailPresets.draftConfig(),true);}}}
LText{font.pixelSize:fontSizeBig
text:"CSV & Telemetry"}
DText{font.pixelSize:fontSizeSmall
text:state.trailTelemetryValid&&state.trailTelemetryAgeMs<=1500?"Live (%1 ms age)".arg(state.trailTelemetryAgeMs):state.trailTelemetryValid?"Stale (%1 ms)".arg(state.trailTelemetryAgeMs):"Waiting for telemetry"}
NText{width:parent.width-0.4*unit
font.pixelSize:fontSizeSmall
text:state.trailCsvRecording?"Recording CSV: %1 samples".arg(state.trailCsvSampleCount):state.trailCsvSampleCount>0?"CSV buffer: %1 samples".arg(state.trailCsvSampleCount):"CSV buffer: empty"}
RowLayout{width:parent.width-0.4*unit
Button{text:state.trailCsvRecording?"Stop CSV":"Record CSV"
Layout.fillWidth:true
enabled:(state.commsState===state.comms_Initialized||state.trailCsvRecording)&&!state.trailCsvUploading
onClicked:{if(state.trailCsvRecording){state.stopTrailCsvRecording();}else{state.startTrailCsvRecording();}}}
Button{text:"Clear"
Layout.fillWidth:true
enabled:state.trailCsvSampleCount>0&&!state.trailCsvRecording&&!state.trailCsvUploading
onClicked:{state.clearTrailCsvRecording();}}}
TextField{id:trailUploadNoteInput
width:parent.width-0.4*unit
placeholderText:"Ride note (optional, cleared on upload)"
enabled:!state.trailCsvUploading
maximumLength:200}
RowLayout{width:parent.width-0.4*unit
Button{text:state.trailCsvUploading?"Uploading...":"Upload CSV"
Layout.fillWidth:true
enabled:state.trailCsvSampleCount>0&&!state.trailCsvUploading
onClicked:{uploadTrailCsv(trailUploadNoteInput.text);}}
Button{text:"Setup"
enabled:!state.trailCsvUploading
onClicked:{csvUploadConfigDialog.show();}}}
DText{width:parent.width-0.4*unit
visible:state.trailCsvUploadStatus.length>0
wrapMode:Text.Wrap
font.pixelSize:fontSizeSmall
text:state.trailCsvUploadStatus}
RowLayout{width:parent.width-0.4*unit
Button{text:"CSV Text Box"
Layout.fillWidth:true
enabled:state.trailCsvSampleCount>0
onClicked:{csvExportDialog.show(state.buildTrailCsv(),state.trailCsvSampleCount);}}
Button{text:"Copy CSV"
Layout.fillWidth:true
enabled:state.trailCsvSampleCount>0
onClicked:{copyTrailCsvToClipboard(state.buildTrailCsv(),state.trailCsvSampleCount);}}}
RowLayout{width:parent.width-0.4*unit
NText{Layout.fillWidth:true
text:"a_load / s_v / theta:"}
LText{text:state.trailLoadKnown?"%1 m/s² / %2 / %3°".arg(toFixed2Zero(state.trailALoad)).arg(toFixed2Zero(state.trailSv)).arg(toFixed2Zero(state.trailThetaLoadActive)):"--"}}
RowLayout{width:parent.width-0.4*unit
NText{Layout.fillWidth:true
text:"v_board / status:"}
LText{text:state.trailTelemetryValid?"%1 m/s | %2".arg(toFixed2Zero(state.trailVBoard)).arg(state.trailObserverStatusLabels[state.trailObserverStatus]??("Status %1".arg(state.trailObserverStatus))):"--"}}}}}
}
NText{id:bottomLine
Layout.fillWidth:true
font.pixelSize:0.2*unit
horizontalAlignment:Text.AlignHCenter
text:"Float Out Boy 0.1.0"}}}
