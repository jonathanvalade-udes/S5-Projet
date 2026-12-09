// Vérifie que le catalogue des réglages de l'interface web (PARAMS dans web/app.js) colle au code du robot :
//   - chaque réglage est bien accepté par son service (la clé existe dans le code C++) ;
//   - chaque valeur « actuelle » (live) existe dans le JSON de télémétrie produit par ProtocolHandler.cpp ;
//   - les valeurs par défaut sont celles de fsm.conf ;
//   - les limites affichées (hard) sont celles que le robot applique vraiment ;
//   - le catalogue est cohérent (pas de doublon, défaut dans les limites, groupes existants).
// Lancement : node tools/telemetryClient/tests/test_params_catalogue.js   (depuis la racine du dépôt)

const fs = require('fs');
const path = require('path');
const vm = require('vm');

const ROOT = path.resolve(__dirname, '..', '..', '..');
const read = (rel) => fs.readFileSync(path.join(ROOT, rel), 'utf8');

let failures = 0;
function check(ok, message) {
    if (!ok) {
        failures++;
        console.error('  ÉCHEC : ' + message);
    }
}

// --- Charge app.js avec un faux navigateur, juste pour lire PARAMS et PARAM_GROUPS ---
const sandbox = {
    window: { addEventListener() {} },
    document: { getElementById: () => null, createElement: () => ({}) },
    EventSource: function () {},
    console,
};
vm.createContext(sandbox);
vm.runInContext(read('tools/telemetryClient/web/app.js'), sandbox);
const PARAMS = vm.runInContext('PARAMS', sandbox);
const GROUPS = vm.runInContext('PARAM_GROUPS', sandbox);

// --- Sources du robot ---
const serviceSource = {
    FSM: read('services/FSM/src/FSM.cpp') + read('services/FSM/inc/AvoidanceSettings.hpp') + read('services/FSM/inc/ObstacleTuning.hpp'),
    MOTORS: read('services/Motors/src/Motors.cpp'),
    SENSORS: read('services/Sensors/src/Sensors.cpp'),
};
const protocol = read('tools/telemetryClient/src/ProtocolHandler.cpp');
const fsmConf = {};
for (const line of read('fsm.conf').split(/\r?\n/)) {
    const m = line.match(/^([A-Z0-9_]+)=([-0-9.eE]+)/);
    if (m) fsmConf[m[1]] = parseFloat(m[2]);
}

// Champs de télémétrie de chaque section « config » : du marqueur jusqu'à la fin du bloc
function configFields(root) {
    const start = protocol.indexOf(`"\\"${root}\\":{"`);
    const cfg = protocol.indexOf('"\\"config\\":{"', start);
    const end = protocol.indexOf('ss << "},";', cfg);
    const names = new Set();
    for (const m of protocol.slice(cfg, end).matchAll(/\\"([a-z0-9_]+)\\":/g)) names.add(m[1]);
    return names;
}
const telemetryFields = { fsm: configFields('fsm'), sensors: configFields('sensors'), motors: configFields('motors') };
const avoidanceFields = new Set(
    [...protocol.slice(protocol.indexOf('\\"avoidance\\"'), protocol.indexOf('ss << "},";', protocol.indexOf('\\"avoidance\\"')))
        .matchAll(/\\"([a-z0-9_]+)\\":/g)].map((m) => m[1]));

// Limites réellement appliquées par le robot, lues dans le code
function tableLimits(header, key) {
    const m = header.match(new RegExp(`\\{"${key}",\\s*&\\w+::\\w+,\\s*([-0-9.]+)f?,\\s*([-0-9.]+)f?\\}`));
    return m ? [parseFloat(m[1]), parseFloat(m[2])] : null;
}
const avoidHeader = read('services/FSM/inc/AvoidanceSettings.hpp');
const tuningHeader = read('services/FSM/inc/ObstacleTuning.hpp');
const navCpp = read('services/FSM/src/FsmNavigator.cpp');
const calibrationHeader = read('services/libs/shared-headers/control/picar_constants.hpp');
const minimumSpeed = Number(navCpp.match(/MIN_SPEED_MPS = ([0-9.]+)f/)[1]);
const maximumSpeed = Number(calibrationHeader.match(/PHYSICAL_SPEED_AT_HALF_THROTTLE = ([0-9.]+)f/)[1]);
const fsmCpp = read('services/FSM/src/FSM.cpp');
const sensorsCpp = read('services/Sensors/src/Sensors.cpp');
const navHeader = read('services/FSM/inc/FsmNavigator.hpp');
const polyHeader = read('services/FSM/inc/PolynomialLineTracker.hpp');
const accelerationLimit = (key) => Number(navHeader.match(new RegExp(key + ' = ([0-9.]+)f'))[1]);
const pauseLimit = (key) => Number(avoidHeader.match(new RegExp(key + ' = ([0-9.]+)f'))[1]);
const finishSensorLimit = (key) => Number(polyHeader.match(new RegExp(key + ' = (\\d+)'))[1]);
const robotLimits = {
    'FSM.AVOID_POST_REVERSE_WAIT_S': [pauseLimit('MIN_POST_REVERSE_WAIT_S'), pauseLimit('MAX_POST_REVERSE_WAIT_S')],
    'FSM.MAX_ACCELERATION': [accelerationLimit('MIN_ACCELERATION'), accelerationLimit('CUP_ACCEL_LIMIT')],
    'FSM.FINISH_STOP_DIST_M': [accelerationLimit('MIN_FINISH_STOP_DIST_M'), accelerationLimit('MAX_FINISH_STOP_DIST_M')],
    'FSM.FINISH_MIN_SENSORS': [finishSensorLimit('MIN_FINISH_MIN_SENSORS'), finishSensorLimit('MAX_FINISH_MIN_SENSORS')],
    'FSM.CURVE_SLOWDOWN_GAIN': [accelerationLimit('MIN_CURVE_SLOWDOWN_GAIN'), accelerationLimit('MAX_CURVE_SLOWDOWN_GAIN')],
    'FSM.SPEED_MPS': [minimumSpeed, maximumSpeed],
    'FSM.LINE_DARKNESS_THRESHOLD': [0.10, 0.90],
    'FSM.HZ': (() => { const m = fsmCpp.match(/m_hz = std::clamp\(static_cast<int>\(value\), (\d+), (\d+)\)/); return m && [parseInt(m[1]), parseInt(m[2])]; })(),
    'SENSORS.FILTER_ALPHA': (() => { const m = sensorsCpp.match(/m_filter_alpha = std::clamp\(value, ([0-9.]+)f, ([0-9.]+)f\)/); return m && [parseFloat(m[1]), parseFloat(m[2])]; })(),
    'SENSORS.MEDIAN_WINDOW': [1, 15],
    'SENSORS.LINE_THRESHOLD': [1, 1023],
};
for (const p of PARAMS) {
    const fromTable = tableLimits(avoidHeader, p.key) || tableLimits(tuningHeader, p.key);
    if (fromTable) robotLimits[`${p.service}.${p.key}`] = fromTable;
}
const stopMin = fsmCpp.match(/m_obstacle_stop_dist_cm = std::max\(value, ([0-9.]+)f\)/);
if (stopMin) robotLimits['FSM.OBSTACLE_STOP_DIST_CM'] = [parseFloat(stopMin[1]), p => p.hard[1]];

// --- Vérifications ---
console.log(`Catalogue : ${PARAMS.length} réglages dans ${GROUPS.length} groupes`);
const seen = new Set();
const groupIds = new Set(GROUPS.map((g) => g.id));
for (const p of PARAMS) {
    const id = `${p.service}.${p.key}`;
    check(!seen.has(id), `doublon : ${id}`);
    seen.add(id);
    check(groupIds.has(p.group), `${id} : groupe inconnu "${p.group}"`);
    check(typeof p.title === 'string' && p.title.length > 0 && typeof p.desc === 'string' && p.desc.length > 20, `${id} : titre ou description manquant`);
    check(p.readOnly || p.options || p.step > 0, `${id} : pas (step) manquant`);

    // Accepté par le service
    const src = serviceSource[p.service];
    check(p.readOnly || (src && src.includes(`"${p.key}"`)), `${id} : la clé n'existe pas dans le code du service ${p.service}`);

    // Cohérence interne
    if (p.hard) check(p.def >= p.hard[0] && p.def <= p.hard[1], `${id} : défaut ${p.def} hors des limites ${p.hard}`);
    if (p.rec) {
        check(p.def >= p.rec[0] && p.def <= p.rec[1], `${id} : défaut ${p.def} hors de la plage conseillée ${p.rec}`);
        if (p.hard) check(p.rec[0] >= p.hard[0] && p.rec[1] <= p.hard[1], `${id} : plage conseillée ${p.rec} dépasse les limites ${p.hard}`);
    }

    // Valeur actuelle présente dans la télémétrie
    if (p.live) {
        const [root, cfg, ...rest] = p.live.split('.');
        const field = rest[rest.length - 1];
        const pool = rest.length === 2 ? avoidanceFields : telemetryFields[root];
        check(cfg === 'config' && pool && pool.has(field), `${id} : "${p.live}" n'existe pas dans le JSON de ProtocolHandler.cpp`);
    }

    // Défaut = fsm.conf
    if (p.service === 'FSM' && p.key in fsmConf) {
        check(Math.abs(fsmConf[p.key] - p.def) < 1e-6, `${id} : défaut ${p.def} différent de fsm.conf (${fsmConf[p.key]})`);
    }

    // Limites affichées = limites du robot
    const limit = robotLimits[id];
    if (limit) {
        check(p.hard, `${id} : le robot limite à ${limit} mais le catalogue n'affiche aucune limite`);
        if (p.hard) {
            const upper = typeof limit[1] === 'function' ? p.hard[1] : limit[1];
            check(Math.abs(p.hard[0] - limit[0]) < 1e-6 && Math.abs(p.hard[1] - upper) < 1e-6, `${id} : limites affichées ${p.hard} ≠ limites du robot ${limit}`);
        }
    } else if (p.hard && p.service === 'FSM') {
        check(false, `${id} : des limites sont affichées (${p.hard}) mais je n'en trouve aucune dans le code du robot`);
    }
}

// Toute clé que le FSM accepte (hors celles volontairement absentes) doit être dans l'interface
const apply = fsmCpp.slice(fsmCpp.indexOf('bool FSM::apply_config_key'));
const acceptedByFsm = [...apply.matchAll(/key == "([A-Z0-9_]+)"/g)].map((m) => m[1]);
for (const key of acceptedByFsm) {
    check(PARAMS.some((p) => p.service === 'FSM' && p.key === key && !p.readOnly), `FSM.${key} est accepté par le FSM mais absent de l'interface`);
}
for (const key of [...avoidHeader.matchAll(/\{"(AVOID_[A-Z0-9_]+)"/g), ...tuningHeader.matchAll(/\{"(OBSTACLE_[A-Z0-9_]+)"/g)].map((m) => m[1])) {
    check(PARAMS.some((p) => p.key === key), `${key} est accepté par le FSM mais absent de l'interface`);
}
const speedControls = PARAMS.filter((p) => p.group === 'speed' && p.unit === 'm/s');
check(speedControls.length === 1 && speedControls[0].key === 'SPEED_MPS', 'un seul réglage de vitesse est attendu');
check(speedControls[0]?.rejectOutsideHard, 'SPEED_MPS doit refuser les valeurs hors limites');
const pause = PARAMS.find((p) => p.key === 'AVOID_POST_REVERSE_WAIT_S');
check(pause?.unit === 's' && pause.group === 'avoid' && pause.rejectOutsideHard && !pause.live &&
    pause.def === pauseLimit('DEFAULT_POST_REVERSE_WAIT_S'),
    'la pause après le recul attend un réglage borné en secondes, sans confirmation télémétrique');
const finishStop = PARAMS.find((p) => p.key === 'FINISH_STOP_DIST_M');
check(finishStop?.unit === 'm' && finishStop.group === 'speed' && finishStop.rejectOutsideHard && !finishStop.live &&
    finishStop.def === accelerationLimit('DEFAULT_FINISH_STOP_DIST_M'),
    'la distance de freinage au T attend un réglage borné en mètres, sans confirmation télémétrique');
const curveSlowdown = PARAMS.find((p) => p.key === 'CURVE_SLOWDOWN_GAIN');
check(curveSlowdown?.service === 'FSM' && curveSlowdown.group === 'line' && curveSlowdown.rejectOutsideHard && !curveSlowdown.live &&
    curveSlowdown.def === accelerationLimit('DEFAULT_CURVE_SLOWDOWN_GAIN'),
    'le ralentissement en courbe attend un gain borné dans le suivi de ligne, désactivé par défaut');
const acceleration = PARAMS.find((p) => p.key === 'MAX_ACCELERATION');
check(acceleration?.rejectOutsideHard && !acceleration.readOnly && acceleration.live === 'fsm.config.max_acceleration',
    'la limite d’accélération doit être modifiable et confirmée par la télémétrie');
for (const key of ['AUTO_START_DELAY', 'MAX_POWER_PCT', 'STRAIGHT_CRUISE_SPEED', 'MIN_CURVE_SPEED',
    'CURVE_SAFETY_FACTOR', 'REVERSE_SPEED', 'AVOID_DIAG_SPEED', 'AVOID_RETURN_SPEED',
    'AVOID_TIME_1_S', 'AVOID_DIAG_TIME_S', 'AVOID_TIME_2_S', 'AVOID_PARALLEL_TIME_S', 'AVOID_TIME_3_S', 'AVOID_RETURN_TIME_S',
    'AVOID_ANGLE_1_DEG', 'AVOID_TURN_AWAY_DIST_M', 'AVOID_DIAG_DIST_M',
    'AVOID_ANGLE_2_DEG', 'AVOID_TURN_OPPOSITE_DIST_M', 'AVOID_PARALLEL_DIST_M',
    'AVOID_ANGLE_3_DEG', 'AVOID_TURN_TO_LINE_DIST_M']) {
    check(!PARAMS.some((p) => p.key === key), `${key} ne devrait plus être dans l’interface`);
}

async function checkAccelerationFlow() {
    const assert = require('node:assert/strict');
    const requests = [];
    const timers = [];
    sandbox.requests = requests;
    sandbox.timers = timers;
    sandbox.setTimeout = (cb) => timers.push(cb);
    sandbox.fetch = async (url, options) => {
        requests.push([url, JSON.parse(options.body)]);
        return { ok: !sandbox.failRequest, status: 503, json: async () => ({}) };
    };
    const run = (code) => vm.runInContext(code, sandbox);
    run(`
        logConsole = () => {};
        const accel = PARAMS.find((p) => p.key === 'MAX_ACCELERATION');
        const speedState = {
            p: accel, input: { value: '0.40', classList: { toggle() {} } },
            row: { classList: { remove() {}, toggle() {} } },
            hint: {}, live: {}, liveSeen: true, liveRevision: 0, touched: false
        };
        paramState[paramId(accel)] = speedState;
    `);
    await run('applyParam(accel)');
    assert.deepEqual(requests[0], ['/api/command', { service: 'FSM', key: 'MAX_ACCELERATION', value: 0.4 }]);
    assert.match(run('speedState.live.textContent'), /En attente/);
    run('updateParamsLive({ fsm: { config: { max_acceleration: 0.4 } } })');
    assert.match(run('speedState.live.textContent'), /Confirmé/);
    run("speedState.input.value = '0.5'");
    await run('applyParam(accel)');
    timers.at(-1)();
    assert.match(run('speedState.live.textContent'), /non confirmé.*0.4/);
    sandbox.failRequest = true;
    await run('applyParam(accel)');
    assert.match(run('speedState.live.textContent'), /Envoi échoué.*0.4/);
    run("speedState.input.value = '0.74'");
    await run('applyParam(accel)');
    assert.equal(requests.length, 3);
    assert.match(run('speedState.hint.textContent'), /0.735/);
}

async function checkPostReversePauseFlow() {
    const assert = require('node:assert/strict');
    const requests = [];
    sandbox.fetch = async (url, options) => {
        requests.push([url, JSON.parse(options.body)]);
        return { ok: true, json: async () => ({}) };
    };
    const run = (code) => vm.runInContext(code, sandbox);
    run(`
        const pauseParam = PARAMS.find((p) => p.key === 'AVOID_POST_REVERSE_WAIT_S');
        const pauseState = {
            p: pauseParam, input: { value: '0.50', classList: { toggle() {} } },
            row: { classList: { remove() {} } }, hint: {}, live: {}, touched: true
        };
        paramState[paramId(pauseParam)] = pauseState;
    `);
    await run('applyParam(pauseParam)');
    assert.deepEqual(requests[0], ['/api/command', { service: 'FSM', key: 'AVOID_POST_REVERSE_WAIT_S', value: 0.5 }]);
    assert.match(run('pauseState.live.textContent'), /Demande envoyée.*Application non confirmée/);
    run("pauseState.input.value = '5.01'");
    await run('applyParam(pauseParam)');
    assert.equal(requests.length, 1);
    assert.match(run('pauseState.hint.textContent'), /0 à 5 s/);
}

async function checkFinishStopFlow() {
    const assert = require('node:assert/strict');
    const requests = [];
    sandbox.fetch = async (url, options) => {
        requests.push([url, JSON.parse(options.body)]);
        return { ok: true, json: async () => ({}) };
    };
    const run = (code) => vm.runInContext(code, sandbox);
    run(`
        const finishParam = PARAMS.find((p) => p.key === 'FINISH_STOP_DIST_M');
        const finishState = {
            p: finishParam, input: { value: '0.30', classList: { toggle() {} } },
            row: { classList: { remove() {} } }, hint: {}, live: {}, touched: true
        };
        paramState[paramId(finishParam)] = finishState;
    `);
    await run('applyParam(finishParam)');
    assert.deepEqual(requests[0], ['/api/command', { service: 'FSM', key: 'FINISH_STOP_DIST_M', value: 0.3 }]);
    assert.match(run('finishState.live.textContent'), /Demande envoyée.*Application non confirmée/);
    run("finishState.input.value = '0.02'");
    await run('applyParam(finishParam)');
    assert.equal(requests.length, 1);
}

checkAccelerationFlow().then(checkPostReversePauseFlow).then(checkFinishStopFlow).then(() => {
    if (failures > 0) process.exitCode = 1;
    else console.log('test_params_catalogue : tous les tests passent');
}).catch((error) => {
    console.error(error);
    process.exitCode = 1;
});
