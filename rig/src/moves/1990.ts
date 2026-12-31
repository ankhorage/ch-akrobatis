import { humanoidRig } from '../humanoid.ts';
import { axisAngle, multiply, Y, Z } from '../math.ts';
import { defineMotion } from '../motion.ts';

/** One-handed, repeatable 1990 reference loop.
 * The straight right arm and wrist are posed so the palm normal faces the
 * floor. The fixed palm is the rotational pivot. Leg tracks gather and
 * open slightly around the revolution without changing the support pose.
 * This is a kinematic animation, not a balance or force simulation. */
export const nineteenNinety=defineMotion(humanoidRig,{
  id:'1990',
  loop:true,
  basePose:{
    root:{rotation:multiply(axisAngle(Y,35),axisAngle(Z,200))},
    joints:{
      // Fitted against the rig's shoulder and wrist axes, not world-space bones.
      clavicleR:{elevation:30,protraction:-10},
      shoulderR:{flexion:-25.74574130,abduction:125.00327632,axialRotation:-26.99163941},
      wristR:{flexion:-75},
      shoulderL:{flexion:38,abduction:73,axialRotation:-20},
      elbowL:{flexion:88},
      wristL:{flexion:10},
      hipL:{flexion:9,abduction:23},
      kneeL:{flexion:5},
      ankleL:{dorsiflexion:-35},
      toeL:{extension:-12},
      hipR:{flexion:12,abduction:15,axialRotation:-5},
      kneeR:{flexion:39},
      ankleR:{dorsiflexion:-32},
      toeR:{extension:-10},
    }
  },
  channels:[
    {kind:'rootRotation',axis:Y,space:'world'},
    {kind:'joint',joint:'hipL',channel:'abduction'},
    {kind:'joint',joint:'hipR',channel:'abduction'},
    {kind:'joint',joint:'kneeR',channel:'flexion'},
  ],
  matrix:[
    [0,0,23,15,39],
    [.25,90,20,18,35],
    [.5,180,17,21,31],
    [.75,270,20,18,35],
    [1,360,23,15,39],
  ],
  contacts:[{marker:'palmR',target:[0,0,0],from:0,to:1}],
  contactIK:{joints:[],allowRootTranslation:true},
});
