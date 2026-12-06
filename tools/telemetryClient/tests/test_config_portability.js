// Vérifie les fonctions pures d'export et d'import de configuration JSON dans web/app.js.
// Lancement : node tools/telemetryClient/tests/test_config_portability.js

const assert = require('assert');
const fs = require('fs');
const path = require('path');
const vm = require('vm');

const ROOT = path.resolve(__dirname, '..', '..', '..');
const appJs = fs.readFileSync(path.join(ROOT, 'tools/telemetryClient/web/app.js'), 'utf8');

const sandbox = {
    window: { addEventListener() {} },
    document: { getElementById: () => null, createElement: () => ({}) },
    EventSource: function () {},
    console,
};
vm.createContext(sandbox);
vm.runInContext(appJs, sandbox);

const PARAMS = vm.runInContext('PARAMS', sandbox);
const { buildConfigExport, parseConfigImport } = sandbox;
assert(Array.isArray(PARAMS) && PARAMS.length > 0, 'PARAMS doit être chargé');

// 1. Aller-retour export -> import avec valeurs personnalisées
const customValues = {
    'FSM.SPEED_MPS': 0.28,
    'FSM.LINE_KP': 0.65,
};
const fixedDate = new Date('2026-12-06T12:00:00.000Z');
const exported = buildConfigExport(customValues, PARAMS, fixedDate);
assert.strictEqual(exported.version, 1);
assert.strictEqual(exported.exportedAt, '2026-12-06T12:00:00.000Z');
assert.strictEqual(exported.params['FSM.SPEED_MPS'], 0.28);
assert.strictEqual(exported.params['FSM.LINE_KP'], 0.65);
assert.strictEqual(Object.keys(exported.params).length, PARAMS.length);

const roundTrip = parseConfigImport(JSON.stringify(exported), PARAMS);
assert.strictEqual(roundTrip.ok, true);
assert.strictEqual(roundTrip.unknown.length, 0);
assert.strictEqual(roundTrip.invalid.length, 0);
assert.strictEqual(roundTrip.valid['FSM.SPEED_MPS'], 0.28);
assert.strictEqual(roundTrip.valid['FSM.LINE_KP'], 0.65);

// 2. Format JSON plat de secours
const flatResult = parseConfigImport(JSON.stringify({ 'FSM.SPEED_MPS': '0.22', 'MOTORS.HZ': 120 }), PARAMS);
assert.strictEqual(flatResult.ok, true);
assert.strictEqual(flatResult.valid['FSM.SPEED_MPS'], 0.22);
assert.strictEqual(flatResult.valid['MOTORS.HZ'], 120);

// 3. JSON invalide ou structure incorrecte
const badJson = parseConfigImport('{not valid json', PARAMS);
assert.strictEqual(badJson.ok, false);

const arrayJson = parseConfigImport('[1, 2, 3]', PARAMS);
assert.strictEqual(arrayJson.ok, false);

const badParamsProp = parseConfigImport(JSON.stringify({ version: 1, params: 'oops' }), PARAMS);
assert.strictEqual(badParamsProp.ok, false);

// 4. Clés inconnues et valeurs non numériques
const mixed = parseConfigImport(JSON.stringify({
    version: 1,
    params: {
        'FSM.SPEED_MPS': 0.25,
        'UNKNOWN.KEY': 42,
        'FSM.LINE_KP': 'abc',
        'FSM.LINE_KD': null,
    },
}), PARAMS);
assert.strictEqual(mixed.ok, true);
assert.deepEqual(mixed.valid, { 'FSM.SPEED_MPS': 0.25 });
assert.deepEqual(mixed.unknown, ['UNKNOWN.KEY']);
assert.strictEqual(mixed.invalid.length, 2);
assert.strictEqual(mixed.invalid[0].id, 'FSM.LINE_KP');
assert.strictEqual(mixed.invalid[1].id, 'FSM.LINE_KD');

console.log('test_config_portability : tous les tests passent');
