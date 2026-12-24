'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const planner=require('../articulated-planner.js');

const params={
 wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
 trailerKingpinToFront:1.5,trailerLength:13.6,trailerWidth:2.55,
 trailerAxleSpacing:1.3,tractorSteeringTrack:2.05,
 tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.11,
 tireLength:0.72,tireWidth:0.44
};

test('reverse swept clearance rejects chord motion longer than the integration step',()=>{
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:-0.05,y:0,psi:0,psiT:0,gear:-1,steer:0,stepDistance:0.01}
 ];
 assert.throws(
  ()=>planner.analyzeTrajectoryClearance(states,[],params),
  /moves farther than its integration stepDistance/
 );
});
