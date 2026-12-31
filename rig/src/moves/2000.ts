import { humanoidRig } from '../humanoid.ts';
import { axisAngle, multiply, X, Y, Z } from '../math.ts';
import { defineMotion } from '../motion.ts';

/** Loop the inverted two-hand spin rather than its one-off floor entry.
 * The lower right palm is on the floor, the left palm on the back of the
 * right hand. The two contacts share a vertical rotation axis. Their .05
 * separation is twice the canonical palm marker's normal offset.
 * Both arms remain extended while the legs open, gather and alternate.
 * This is authored kinematics, not a friction or balance simulation. */
export const twoThousand=defineMotion(humanoidRig,{
  id:'2000',
  loop:true,
  basePose:{
    root:{rotation:multiply(axisAngle(X,17),axisAngle(Z,182))},
    joints:{
      // Fitted against the canonical rig's arm axes with both palms flat.
      clavicleL:{elevation:10,protraction:10},
      shoulderL:{flexion:137.15414241,abduction:-11.68106942,axialRotation:-2.74584405},
      elbowL:{flexion:13.98184977},
      forearmL:{pronation:-28.18158062},
      wristL:{flexion:-73.73874738,deviation:1.60410852},
      clavicleR:{elevation:25,protraction:10},
      shoulderR:{flexion:121.13594817,abduction:61.29940375,axialRotation:-41.06693885},
      elbowR:{flexion:8.75760488},
      forearmR:{pronation:-55.62322743},
      wristR:{flexion:-71.82060134,deviation:-3.15945198},
      ankleL:{dorsiflexion:-35},
      ankleR:{dorsiflexion:-35},
      toeL:{extension:-10},
      toeR:{extension:-10}
    }
  },
  channels:[
    {kind:'rootRotation',axis:Y,space:'world'},
    {kind:'joint',joint:'hipL',channel:'flexion'},
    {kind:'joint',joint:'hipL',channel:'abduction'},
    {kind:'joint',joint:'kneeL',channel:'flexion'},
    {kind:'joint',joint:'hipR',channel:'flexion'},
    {kind:'joint',joint:'hipR',channel:'abduction'},
    {kind:'joint',joint:'kneeR',channel:'flexion'}
  ],
  // One complete revolution, with alternating asymmetrical leg extensions.
  matrix:[
    [0,0,4,6,3,7,8,5],
    [.15,45,7,10,7,12,30,13],
    [.3,90,5,7,5,13,53,5],
    [.45,135,15,18,22,10,25,12],
    [.6,180,7,9,5,4,7,3],
    [.75,225,12,30,13,7,10,7],
    [.9,270,13,53,5,5,7,5],
    [1.05,315,10,25,12,15,18,22],
    [1.2,360,4,6,3,7,8,5]
  ],
  contacts:[
    {marker:'palmR',target:[0,0,0],from:0,to:1.2},
    {marker:'palmL',target:[0,.05,0],from:0,to:1.2}
  ],
  contactIK:{joints:[],allowRootTranslation:true,tolerance:1e-8}
});
