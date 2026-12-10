use serde_json::Value;
use std::io::Write;
use std::process::{Command, Stdio};

pub const FLOAT_OUT_BOY_QML: &str = include_str!("../../package/ui.qml");
pub const FLOAT_OUT_BOY_PKGDESC: &str = include_str!("../../package/pkgdesc.qml");

const NODE_QML_HARNESS: &str = r#"
'use strict';
const assert = require('node:assert');
const fs = require('node:fs');
const vm = require('node:vm');

const input = JSON.parse(fs.readFileSync(0, 'utf8'));
const uiQml = input.uiQml;
const pkgdescQml = input.pkgdescQml;
const payload = input.payload || {};

function findMatchingDelim(src, openIdx, openCh, closeCh) {
  let depth = 0;
  let quote = null;
  let inRegex = false;
  let escape = false;
  let prevSig = '';
  for (let i = openIdx; i < src.length; i++) {
    const ch = src[i];
    if (quote) {
      if (escape) {
        escape = false;
      } else if (ch === '\\') {
        escape = true;
      } else if (ch === quote) {
        quote = null;
        prevSig = ')';
      }
      continue;
    }
    if (inRegex) {
      if (escape) {
        escape = false;
      } else if (ch === '\\') {
        escape = true;
      } else if (ch === '/') {
        inRegex = false;
        prevSig = ')';
      }
      continue;
    }
    if (ch === '"' || ch === "'") {
      quote = ch;
      continue;
    }
    if (ch === '/' && '=(!:,;?&|[{'.includes(prevSig)) {
      inRegex = true;
      continue;
    }
    if (ch === openCh) depth++;
    else if (ch === closeCh) {
      depth--;
      if (depth === 0) return i;
    }
    if (!/\s/.test(ch)) prevSig = ch;
  }
  throw new Error('Unmatched ' + openCh + ' starting at ' + openIdx);
}

function extractBlockByPattern(src, regex) {
  const match = regex.exec(src);
  if (!match) throw new Error('Could not find QML block matching ' + regex);
  const braceStart = src.indexOf('{', match.index);
  const braceEnd = findMatchingDelim(src, braceStart, '{', '}');
  return src.slice(braceStart + 1, braceEnd);
}

function splitTopStatements(body) {
  const stmts = [];
  let braceDepth = 0;
  let bracketDepth = 0;
  let parenDepth = 0;
  let quote = null;
  let inRegex = false;
  let escape = false;
  let prevSig = '';
  let start = 0;

  for (let i = 0; i < body.length; i++) {
    const ch = body[i];
    if (quote) {
      if (escape) escape = false;
      else if (ch === '\\') escape = true;
      else if (ch === quote) { quote = null; prevSig = ')'; }
      continue;
    }
    if (inRegex) {
      if (escape) escape = false;
      else if (ch === '\\') escape = true;
      else if (ch === '/') { inRegex = false; prevSig = ')'; }
      continue;
    }
    if (ch === '"' || ch === "'") { quote = ch; continue; }
    if (ch === '/' && '=(!:,;?&|[{'.includes(prevSig)) { inRegex = true; continue; }

    if (ch === '{') braceDepth++;
    else if (ch === '}') {
      braceDepth--;
      if (braceDepth === 0 && bracketDepth === 0 && parenDepth === 0) {
        const piece = body.slice(start, i + 1).trim();
        if (piece) stmts.push(piece);
        start = i + 1;
        prevSig = '}';
        continue;
      }
    }
    else if (ch === '[') bracketDepth++;
    else if (ch === ']') bracketDepth--;
    else if (ch === '(') parenDepth++;
    else if (ch === ')') parenDepth--;
    else if ((ch === '\n' || ch === ';') && braceDepth === 0 && bracketDepth === 0 && parenDepth === 0) {
      const piece = body.slice(start, i).trim();
      if (piece) stmts.push(piece);
      start = i + 1;
      prevSig = ch;
      continue;
    }
    if (!/\s/.test(ch)) prevSig = ch;
  }
  const tail = body.slice(start).trim();
  if (tail) stmts.push(tail);
  return stmts;
}

function findTopLevelColon(stmt) {
  let depth = 0;
  let quote = null;
  let escape = false;
  for (let i = 0; i < stmt.length; i++) {
    const ch = stmt[i];
    if (quote) {
      if (escape) escape = false;
      else if (ch === '\\') escape = true;
      else if (ch === quote) quote = null;
      continue;
    }
    if (ch === '"' || ch === "'") { quote = ch; continue; }
    if ('{[('.includes(ch)) depth++;
    else if ('}])'.includes(ch)) depth--;
    else if (ch === ':' && depth === 0) return i;
  }
  return -1;
}

function createHostEnvironment() {
  let nowMs = 1_000_000;
  let sentAppData = [];
  let statusMessages = [];
  let configWrites = [];
  let applyConfigCalls = [];
  let customConfigsLoaded = true;
  let portConnected = true;
  let useImperial = true;

  const settingsStores = new Map();
  function getSettingsStore(category) {
    if (!settingsStores.has(category)) settingsStores.set(category, new Map());
    return settingsStores.get(category);
  }

  function makeParamMap() {
    const schema = {
      'meta.is_default': { type: 'Bool', val: false },
      disabled: { type: 'Bool', val: false },
      kp: { type: 'Double', min: 0, max: 100, val: 20.0 },
      kp2: { type: 'Double', min: 0, max: 5, val: 0.6 },
      ki: { type: 'Double', min: 0, max: 0.2, val: 0.005 },
      ki_limit: { type: 'Double', min: 0, max: 90, val: 30.0 },
      mahony_kp: { type: 'Double', min: 0, max: 10, val: 2.0 },
      mahony_kp_roll: { type: 'Double', min: 0, max: 10, val: 1.4 },
      tiltback_constant: { type: 'Double', min: -30, max: 30, val: 0.0 },
      tiltback_constant_erpm: { type: 'Int', min: 0, max: 10000, val: 500 },
      tiltback_variable_max: { type: 'Double', min: 0, max: 30, val: 0.0 },
      tiltback_variable: { type: 'Double', min: 0, max: 10, val: 0.3 },
      tiltback_variable_erpm: { type: 'Int', min: 0, max: 10000, val: 0 },
      noseangling_speed: { type: 'Double', min: 0, max: 50, val: 5.0 },
      tiltback_return_speed: { type: 'Double', min: 0, max: 50, val: 15.0 },
      tiltback_duty: { type: 'Double', min: 0.1, max: 0.99, val: 0.85 },
      tiltback_duty_angle: { type: 'Double', min: 0, max: 30, val: 10.0 },
      tiltback_duty_speed: { type: 'Double', min: 0, max: 50, val: 3.0 },
      is_dutybeep_enabled: { type: 'Bool', val: true },
      tiltback_hv: { type: 'Double', min: 10, max: 120, val: 84.0 },
      tiltback_hv_angle: { type: 'Double', min: 0, max: 30, val: 10.0 },
      tiltback_hv_speed: { type: 'Double', min: 0, max: 50, val: 3.0 },
      tiltback_lv: { type: 'Double', min: 10, max: 120, val: 60.0 },
      tiltback_lv_angle: { type: 'Double', min: 0, max: 30, val: 10.0 },
      tiltback_lv_speed: { type: 'Double', min: 0, max: 50, val: 3.0 },
      tiltback_speed: { type: 'Double', min: 0, max: 50, val: 20.0 },
      persistent_fatal_error: { type: 'Bool', val: false },
      fault_adc1: { type: 'Double', min: 0, max: 5, val: 2.0 },
      fault_adc2: { type: 'Double', min: 0, max: 5, val: 2.0 },
      fault_pitch: { type: 'Int', min: 45, max: 90, val: 60 },
      'hardware.mode_enum': { type: 'Enum', enums: ['Off', 'On', 'Auto'], val: 1 },
      'haptic.pattern': { type: 'Bitfield', min: 0, max: 255, val: 3 },
      'meta.tag': { type: 'String', val: 'stock' },
      si_battery_cells: { type: 'Int', min: 1, max: 30, val: 16 },
      l_temp_motor_start: { type: 'Double', min: 0, max: 150, val: 85.0 },
      l_temp_fet_start: { type: 'Double', min: 0, max: 150, val: 80.0 },
      l_current_min: { type: 'Double', min: -300, max: 0, val: -60.0 },
      l_current_max: { type: 'Double', min: 0, max: 300, val: 80.0 },
      l_in_current_min: { type: 'Double', min: -200, max: 0, val: -30.0 },
      l_in_current_max: { type: 'Double', min: 0, max: 200, val: 50.0 },
    };
    return {
      _schema: schema,
      isParamDouble: (n) => schema[n]?.type === 'Double',
      isParamInt: (n) => schema[n]?.type === 'Int',
      isParamEnum: (n) => schema[n]?.type === 'Enum',
      isParamBool: (n) => schema[n]?.type === 'Bool',
      isParamQString: (n) => schema[n]?.type === 'String',
      isParamBitfield: (n) => schema[n]?.type === 'Bitfield',
      getParamDouble: (n) => schema[n]?.val ?? 0,
      getParamInt: (n) => schema[n]?.val ?? 0,
      getParamEnum: (n) => schema[n]?.val ?? 0,
      getParamBool: (n) => schema[n]?.val ?? false,
      getParamQString: (n) => schema[n]?.val ?? '',
      getParamEnumNames: (n) => schema[n]?.enums ?? [],
      getParamMinDouble: (n) => schema[n]?.min ?? -1e9,
      getParamMaxDouble: (n) => schema[n]?.max ?? 1e9,
      getParamMinInt: (n) => schema[n]?.min ?? -1e9,
      getParamMaxInt: (n) => schema[n]?.max ?? 1e9,
      getLongName: (n) => n,
      getParamSubgroups: (g) => g === 'General' ? ['Tune', 'Safety'] : [],
      getParamsFromSubgroup: (g, sg) => sg === 'Tune'
        ? ['kp', 'kp2', 'ki', 'ki_limit', 'mahony_kp', 'mahony_kp_roll', 'tiltback_constant', 'tiltback_constant_erpm', 'tiltback_variable_max', 'tiltback_variable', 'tiltback_variable_erpm', 'noseangling_speed']
        : ['tiltback_return_speed', 'tiltback_duty', 'tiltback_duty_angle', 'tiltback_duty_speed', 'is_dutybeep_enabled', 'tiltback_hv_angle', 'tiltback_hv_speed', 'tiltback_lv_angle', 'tiltback_lv_speed', 'persistent_fatal_error', 'disabled', 'fault_adc1', 'fault_adc2', 'tiltback_hv', 'tiltback_lv', 'tiltback_speed'],
      updateParamDouble: (n, v) => { if (schema[n]) schema[n].val = v; },
      updateParamInt: (n, v) => { if (schema[n]) schema[n].val = v; },
      updateParamBool: (n, v) => { if (schema[n]) schema[n].val = v; },
      updateParamEnum: (n, v) => { if (schema[n]) schema[n].val = v; },
      updateParamString: (n, v) => { if (schema[n]) schema[n].val = v; },
    };
  }

  const mcConfig = makeParamMap();
  const pkgConfig = makeParamMap();

  const vescCommands = {
    sendCustomAppData: (buf) => {
      sentAppData.push(Array.from(new Uint8Array(buf)));
    },
    customConfigSet: (idx, cfg) => {
      configWrites.push({ idx, kp: cfg.getParamDouble('kp') });
    },
    getValuesSetup: () => {},
  };

  const VescIf = {
    commands: () => vescCommands,
    mcConfig: () => mcConfig,
    customConfig: () => pkgConfig,
    customConfigsLoaded: () => customConfigsLoaded,
    isPortConnected: () => portConnected,
    useImperialUnits: () => useImperial,
    getLastBleAddr: () => '26-7e-6a-4a-57',
    getBleName: () => 'Space Cadet',
    storeBleName: () => {},
    storeSettings: () => {},
    getLastFwRxParams: () => ({ major: 6, minor: 5 }),
    emitStatusMessage: (msg, ok) => statusMessages.push({ msg, ok }),
    emitMessageDialog: () => {},
  };

  const ctxObj = {
    Date: Object.assign(function FakeDate() { return { toISOString: () => '2026-01-01T00:00:00Z' }; }, { now: () => nowMs }),
    print: () => {},
    Qt: { callLater: (fn) => fn(), platform: { os: 'linux' } },
    Utility: { getAppHexColor: (c) => '#' + c, requestFilePermission: () => true },
    VescIf,
    vescCommands,
    chargingInfo: { current: 0, voltage: 0 },
    batteryBar: { value: 0 },
    odometer: { value: 0 },
    tachometer: { value: 0 },
    consumption: { add: () => {} },
    leftSensor: { on: false },
    rightSensor: { on: false },
    packageConnectionWatchdog: { restart: () => {} },
    applyConfigDialog: {
      visible: false,
      show: (cfg, auto, isTune) => applyConfigCalls.push({ cfg, auto, isTune }),
      open: () => {},
    },
    trailUploadNoteInput: { text: '' },
    csvUploadConfigDialog: { show: () => {} },
    trailPage: {},
    __setNowMs: (ms) => { nowMs = ms; },
    __advanceNowMs: (delta) => { nowMs += delta; },
    __takeSentAppData: () => { const out = sentAppData; sentAppData = []; return out; },
    __takeStatusMessages: () => { const out = statusMessages; statusMessages = []; return out; },
    __takeConfigWrites: () => { const out = configWrites; configWrites = []; return out; },
    __takeApplyConfigCalls: () => { const out = applyConfigCalls; applyConfigCalls = []; return out; },
    __getSettingsStore: getSettingsStore,
    __pkgConfig: pkgConfig,
    __mcConfig: mcConfig,
  };

  const vmCtx = vm.createContext(ctxObj);
  vm.runInContext(`
    String.prototype.arg = function(val) {
      let minIdx = Infinity;
      let match;
      const re = /%(\\d+)/g;
      while ((match = re.exec(this)) !== null) {
        const n = Number(match[1]);
        if (n < minIdx) minIdx = n;
      }
      if (!Number.isFinite(minIdx)) return String(this);
      return this.replace('%' + minIdx, String(val));
    };
  `, vmCtx);

  function compileQmlObjectBlock(source, blockPattern) {
    const body = extractBlockByPattern(source, new RegExp(blockPattern));
    return instantiateQmlBlock(body, null, true);
  }

  function instantiateQmlBlock(body, outerObj, attachToRoot) {
    const obj = Object.create(null);
    const props = new Map();
    const listeners = new Map();
    const onCompleted = [];
    const subConnections = [];
    const stmts = splitTopStatements(body);
    let settingsCategory = null;

    // Collect assigned identifiers across the entire ui.qml so cross-object writes stay stateful.
    const mutated = new Set();
    let m;
    const assignRe = /\b([A-Za-z_]\w*)\s*=[^=]/g;
    while ((m = assignRe.exec(uiQml)) !== null) {
      mutated.add(m[1]);
    }
    const bracketMutRe = /\b([A-Za-z_]\w*)\[/g;
    while ((m = bracketMutRe.exec(uiQml)) !== null) {
      mutated.add(m[1]);
    }

    function addListener(name, fn) {
      if (!listeners.has(name)) listeners.set(name, []);
      listeners.get(name).push(fn);
    }

    function fireProp(name) {
      const handler = obj['on' + name[0].toUpperCase() + name.slice(1) + 'Changed'];
      if (typeof handler === 'function') handler();
      const extra = listeners.get(name) || [];
      for (const fn of extra) fn();
    }

    function makeWithCode(expr) {
      return outerObj
        ? `with (mainItem) { with (__outer) { with (__self) { return (${expr}); } } }`
        : `with (__self) { return (${expr}); }`;
    }

    function makeWithStmt(blockCode) {
      return outerObj
        ? `with (mainItem) { with (__outer) { with (__self) { ${blockCode} } } }`
        : `with (__self) { ${blockCode} }`;
    }

    const deferredInits = [];
    const reactiveGetters = [];

    for (const stmt of stmts) {
      if (stmt.startsWith('signal ')) {
        const sigHead = stmt.slice(7).trim();
        const paren = sigHead.indexOf('(');
        const sigName = (paren >= 0 ? sigHead.slice(0, paren) : sigHead).trim();
        obj[sigName] = function (...args) {
          const h = obj['on' + sigName[0].toUpperCase() + sigName.slice(1)];
          if (typeof h === 'function') h(...args);
          const extra = listeners.get('sig:' + sigName) || [];
          for (const fn of extra) fn(...args);
        };
        continue;
      }
      if (stmt.startsWith('function ')) {
        const paren = stmt.indexOf('(');
        const fnName = stmt.slice(9, paren).trim();
        const closeParen = findMatchingDelim(stmt, paren, '(', ')');
        const params = stmt.slice(paren + 1, closeParen);
        const fnBody = stmt.slice(stmt.indexOf('{', closeParen) + 1, stmt.lastIndexOf('}'));
        const wrapped = outerObj
          ? `(function(${params}) { with (mainItem) { with (__outer) { with (__self) { ${fnBody} } } } })`
          : `(function(${params}) { with (__self) { ${fnBody} } })`;
        const compiled = vm.runInContext(
          `(function(__self, __outer) { return ${wrapped}; })`,
          vmCtx,
        )(obj, outerObj);
        obj[fnName] = compiled;
        continue;
      }
      if (stmt.startsWith('Component.onCompleted:')) {
        const blk = stmt.slice(stmt.indexOf('{') + 1, stmt.lastIndexOf('}')).replace(/\bvar\s+/g, 'let ');
        onCompleted.push(blk);
        continue;
      }
      const changeMatch = /^on([A-Z]\w*)Changed\s*:\s*\{/.exec(stmt);
      if (changeMatch) {
        const propName = changeMatch[1][0].toLowerCase() + changeMatch[1].slice(1);
        const blk = stmt.slice(stmt.indexOf('{') + 1, stmt.lastIndexOf('}'));
        const fn = vm.runInContext(
          `(function(__self, __outer) { return function() { ${makeWithStmt(blk)} }; })`,
          vmCtx,
        )(obj, outerObj);
        addListener(propName, fn);
        continue;
      }
      if (/^(Timer|Connections|QtObject|Settings)\s*\{/.test(stmt)) {
        const idMatch = /\bid\s*:\s*([A-Za-z_]\w*)/.exec(stmt);
        const subBody = stmt.slice(stmt.indexOf('{') + 1, stmt.lastIndexOf('}'));
        const subObj = instantiateSubObject(stmt, subBody, obj);
        if (idMatch) ctxObj[idMatch[1]] = subObj;
        continue;
      }
      const propMatch = /^(?:readonly\s+)?property\s+(?:alias|var|int|real|bool|string|ConfigParams|Timer|Connections|CodeLoader|[A-Z]\w*)\s+([A-Za-z_]\w*)(?:\s*:\s*([\s\S]+))?$/.exec(stmt);
      if (propMatch) {
        const [, propName, rhs] = propMatch;
        if (stmt.startsWith('property alias ')) {
          const targetExpr = rhs.trim();
          Object.defineProperty(obj, propName, {
            enumerable: true,
            configurable: true,
            get() {
              return vm.runInContext(
                `(function(__self, __outer) { ${makeWithCode(targetExpr)} })`,
                vmCtx,
              )(obj, outerObj);
            },
            set(v) {
              vm.runInContext(
                `(function(__self, __outer, __v) { ${makeWithStmt(targetExpr + ' = __v;')} })`,
                vmCtx,
              )(obj, outerObj, v);
            },
          });
          continue;
        }
        if (rhs && /^(Timer|Connections|Settings|CodeLoader)\s*\{/.test(rhs.trim())) {
          const subBody = rhs.slice(rhs.indexOf('{') + 1, rhs.lastIndexOf('}'));
          const subObj = instantiateSubObject(rhs.trim(), subBody, obj);
          props.set(propName, subObj);
          Object.defineProperty(obj, propName, {
            enumerable: true,
            configurable: true,
            get: () => props.get(propName),
            set: (v) => { props.set(propName, v); fireProp(propName); },
          });
          continue;
        }
        if (rhs && /^QtObject\s*\{/.test(rhs.trim())) {
          const subBody = rhs.slice(rhs.indexOf('{') + 1, rhs.lastIndexOf('}'));
          const subObj = instantiateQmlBlock(subBody, obj, false);
          props.set(propName, subObj);
          Object.defineProperty(obj, propName, {
            enumerable: true,
            configurable: true,
            get: () => props.get(propName),
            set: (v) => { props.set(propName, v); fireProp(propName); },
          });
          if (attachToRoot) obj[propName] = subObj;
          ctxObj[propName] = subObj;
          continue;
        }
        // Decide whether property is a reactive getter binding or mutable state slot.
        const isBlockBinding = rhs && rhs.trim().startsWith('{');
        const isLiteralOrConstructor = !rhs || /^(-?\d|true\b|false\b|null\b|undefined\b|"|'|\[|\(\{)/.test(rhs.trim());
        if (rhs && !mutated.has(propName) && !isLiteralOrConstructor && propName !== 'pkgConfig' && propName !== 'mcConfig') {
          reactiveGetters.push({ propName, rhs: rhs.trim(), isBlockBinding });
        } else {
          props.set(propName, undefined);
          Object.defineProperty(obj, propName, {
            enumerable: true,
            configurable: true,
            get: () => props.get(propName),
            set: (v) => {
              const prev = props.get(propName);
              props.set(propName, v);
              if (prev !== v) fireProp(propName);
            },
          });
          if (rhs) deferredInits.push({ propName, expr: rhs.trim() });
        }
        continue;
      }
      const colonIdx = findTopLevelColon(stmt);
      if (colonIdx > 0) {
        const key = stmt.slice(0, colonIdx).trim();
        const rhs = stmt.slice(colonIdx + 1).trim();
        if (key === 'category') {
          settingsCategory = JSON.parse(rhs);
        } else if (key === 'onTriggered') {
          const blk = rhs.slice(1, -1);
          obj.onTriggered = vm.runInContext(
            `(function(__self, __outer) { return function() { ${makeWithStmt(blk)} }; })`,
            vmCtx,
          )(obj, outerObj);
        }
      }
    }

    for (const { propName, rhs, isBlockBinding } of reactiveGetters) {
      const code = isBlockBinding
        ? `(function(__self, __outer) { ${makeWithStmt(rhs.slice(1, -1))} })`
        : `(function(__self, __outer) { ${makeWithCode(rhs)} })`;
      const getterFn = vm.runInContext(code, vmCtx);
      Object.defineProperty(obj, propName, {
        enumerable: true,
        configurable: true,
        get: () => getterFn(obj, outerObj),
      });
    }

    for (const { propName, expr } of deferredInits) {
      props.set(
        propName,
        vm.runInContext(`(function(__self, __outer) { ${makeWithCode(expr)} })`, vmCtx)(obj, outerObj),
      );
    }

    if (settingsCategory) {
      const store = getSettingsStore(settingsCategory);
      obj.value = (k) => store.has(k) ? store.get(k) : props.get(k);
      obj.setValue = (k, v) => { store.set(k, v); if (props.has(k)) props.set(k, v); };
    }

    for (const blk of onCompleted) {
      vm.runInContext(`(function(__self, __outer) { ${makeWithStmt(blk)} })`, vmCtx)(obj, outerObj);
    }
    return obj;
  }

  function instantiateSubObject(raw, body, parentObj) {
    if (raw.startsWith('Timer')) {
      const sub = instantiateQmlBlock(body, parentObj, false);
      sub.running = false;
      sub.start = () => { sub.running = true; };
      sub.stop = () => { sub.running = false; };
      sub.restart = () => { sub.running = true; };
      sub.trigger = () => { sub.running = false; if (sub.onTriggered) sub.onTriggered(); };
      const idMatch = /\bid\s*:\s*([A-Za-z_]\w*)/.exec(raw);
      if (idMatch) ctxObj[idMatch[1]] = sub;
      return sub;
    }
    if (raw.startsWith('Settings')) {
      return instantiateQmlBlock(body, parentObj, false);
    }
    if (raw.startsWith('Connections')) {
      const sub = instantiateQmlBlock(body, parentObj, false);
      return sub;
    }
    return {};
  }

  // Build mainItem globals first (trailSafetyOverrideKeys + top-level helper functions),
  // stopping before the first nested UI component so mainItem only compiles JS helpers cleanly.
  const mainStart = uiQml.indexOf('Item{id:mainItem') + 'Item{id:mainItem'.length;
  const mainFooterStop = uiQml.indexOf('QtObject{id:board');
  const mainHeaderBlock = uiQml.slice(mainStart, mainFooterStop)
    .replace(/Timer\{[\s\S]*?\n(?=\})/g, '') // skip header Timers cleanly
    .replace(/Timer\{id:packageConnectionWatchdog[\s\S]*?\nTimer\{id:trailPollTimer[\s\S]*?sendGetTrailSessionInfo\(\);\}\}\}/g, '');
  const mainItem = Object.create(null);
  ctxObj.mainItem = mainItem;

  // Compile mainItem's explicit top-level helpers cleanly via regex/delimiter extraction:
  const safetyMatch = /readonly property var trailSafetyOverrideKeys:(\[[^\]]+\])/.exec(uiQml);
  mainItem.trailSafetyOverrideKeys = vm.runInContext(`(${safetyMatch[1]})`, vmCtx);
  mainItem.tabTitle = 'Float Out Boy';
  for (const fnName of ['round', 'toFixed1Zero', 'toFixed2Zero', 'clamp', 'parseVersion', 'versionMajorMinor', 'cmpVersion']) {
    const fnIdx = uiQml.indexOf('function ' + fnName + '(');
    const bodyOpen = uiQml.indexOf('{', fnIdx);
    const bodyClose = findMatchingDelim(uiQml, bodyOpen, '{', '}');
    const fnSrc = uiQml.slice(fnIdx, bodyClose + 1);
    mainItem[fnName] = vm.runInContext(`(${fnSrc})`, vmCtx);
    ctxObj[fnName] = mainItem[fnName];
  }

  const board = compileQmlObjectBlock(uiQml, 'QtObject\\{id:board\\b');
  ctxObj.board = board;
  const vescConfig = compileQmlObjectBlock(uiQml, 'Connections\\{id:vescConfig\\b');
  ctxObj.vescConfig = vescConfig;
  const motorConfig = compileQmlObjectBlock(uiQml, 'Connections\\{id:motorConfig\\b');
  ctxObj.motorConfig = motorConfig;

  const stateBody = extractBlockByPattern(uiQml, /property var state\s*:\s*QtObject\{id:state\b/);
  const state = instantiateQmlBlock(stateBody, mainItem, false);
  mainItem.state = state;
  ctxObj.state = state;

  const alerts = compileQmlObjectBlock(uiQml, 'QtObject\\{id:alerts\\b');
  ctxObj.alerts = alerts;
  const lights = compileQmlObjectBlock(uiQml, 'QtObject\\{id:lights\\b');
  ctxObj.lights = lights;
  const preferences = compileQmlObjectBlock(uiQml, 'Settings\\{id:preferences\\b');
  ctxObj.preferences = preferences;
  const persistentData = compileQmlObjectBlock(uiQml, 'Settings\\{id:persistentData\\b');
  ctxObj.persistentData = persistentData;

  const packageConfig = compileQmlObjectBlock(uiQml, 'Connections\\{id:packageConfig\\b');
  ctxObj.packageConfig = packageConfig;
  const commands = compileQmlObjectBlock(uiQml, 'Connections\\{id:commands\\b');
  ctxObj.commands = commands;
  const tuneManager = compileQmlObjectBlock(uiQml, 'Connections\\{id:tuneManager\\b');
  ctxObj.tuneManager = tuneManager;
  const trailPresets = compileQmlObjectBlock(uiQml, 'QtObject\\{id:trailPresets\\b');
  ctxObj.trailPresets = trailPresets;

  // Wire cross-object Connections present in ui.qml
  const origLoadedSignal = state.onTrailConfigLoadedChanged;
  state.onTrailConfigLoadedChanged = () => {
    if (origLoadedSignal) origLoadedSignal();
    trailPresets.refreshLivePresetLabel();
  };
  const origSyncSignal = state.trailConfigSynced;
  state.trailConfigSynced = (...args) => {
    origSyncSignal(...args);
    trailPresets.refreshLivePresetLabel();
  };

  const vmPayload = vm.runInContext('JSON.parse', vmCtx)(JSON.stringify(payload));
  const userFn = vm.runInContext(
    `(function(env, assert, payload, uiQml, pkgdescQml, compileQmlObjectBlock) {\n${input.testScript}\n})`,
    vmCtx,
  );
  const result = userFn(
    {
      ...ctxObj,
      mainItem,
      board,
      vescConfig,
      motorConfig,
      packageConfig,
      commands,
      tuneManager,
      trailPresets,
      state,
      lights,
      alerts,
      preferences,
      persistentData,
    },
    assert,
    vmPayload,
    uiQml,
    pkgdescQml,
    compileQmlObjectBlock,
  );
  process.stdout.write(JSON.stringify(result ?? { ok: true }));
}

createHostEnvironment();
"#;

pub fn run_node_script(payload: &Value, test_script: &str) -> Value {
    let input_json = serde_json::json!({
        "uiQml": FLOAT_OUT_BOY_QML,
        "pkgdescQml": FLOAT_OUT_BOY_PKGDESC,
        "payload": payload,
        "testScript": test_script,
    });
    let mut child = Command::new("node")
        .arg("-e")
        .arg(NODE_QML_HARNESS)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn `node` to execute QML behavioral checks");
    child
        .stdin
        .as_mut()
        .expect("node stdin")
        .write_all(input_json.to_string().as_bytes())
        .expect("write harness input");
    let output = child.wait_with_output().expect("wait on `node`");
    assert!(
        output.status.success(),
        "Node QML behavioral harness failed ({}):\nstdout: {}\nstderr: {}",
        output.status,
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
    serde_json::from_slice(&output.stdout).expect("parse JSON output from node harness")
}
