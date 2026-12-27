'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');

test('live perception cannot produce route advice before vehicle-model validation',()=>{
 const source=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 const guard=source.indexOf('if(perceptionModeActive){',source.indexOf('async function buildRoute()'));
 const plannerCall=source.indexOf('runPlannerWorker({',source.indexOf('async function buildRoute()'));
 assert.notEqual(guard,-1,'live-perception fail-closed guard must exist');
 assert.notEqual(plannerCall,-1,'planner call must remain present for diagnostic mode');
 assert.ok(guard<plannerCall,'live scan guard must run before planner dispatch');
 const block=source.slice(guard,plannerCall);
 assert.match(block,/физическая модель конкретного тягача и трёхосного полуприцепа не прошла проверку и калибровку/);
 assert.match(block,/plannedRoute=\[\];alternativeRoutes=\[\]/);
 assert.match(block,/return;/);
 assert.match(block,/Не начинайте движение по расчёту TruckVision/);
});
