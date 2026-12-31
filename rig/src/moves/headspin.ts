import { humanoidRig } from '../humanoid.ts';
import { axisAngle, multiply, Y, Z } from '../math.ts';
import { defineMotion } from '../motion.ts';

/** Reference pose fitted to the original inverted Akrobatis pictogram.
 * The tilted body is viewed in profile at phase zero. The neck counter-tilts
 * to keep the crown vertical; the left leg folds outward while the right
 * extends diagonally. All angles remain in the canonical rig's joint limits.
 * Root translation is solved from the crown contact in every sampled frame. */
export const headspin = defineMotion(humanoidRig,{
  id:'headspin',
  loop:true,
  basePose:{
    root:{rotation:multiply(axisAngle(Z,206),axisAngle(Y,-90))},
    joints:{
      neck:{flexion:-26},
      clavicleL:{elevation:-8,protraction:-12},
      shoulderL:{flexion:-47,abduction:33,axialRotation:-24},
      elbowL:{flexion:50},
      clavicleR:{elevation:-6,protraction:-3},
      shoulderR:{flexion:68,abduction:34,axialRotation:-37},
      elbowR:{flexion:37},
      forearmR:{pronation:-8},
      wristR:{flexion:8,deviation:13},
      hipL:{flexion:10,abduction:31,axialRotation:1},
      kneeL:{flexion:70},
      ankleL:{dorsiflexion:-42},
      toeL:{extension:-18},
      hipR:{flexion:58,abduction:13},
      kneeR:{flexion:5},
      ankleR:{dorsiflexion:-45},
      toeR:{extension:-18},
    }
  },
  channels:[{kind:'rootRotation',axis:Y,space:'world'}],
  matrix:[[0,0],[1.2,360]],
  contacts:[{marker:'crown',target:[0,0,0],from:0,to:1.2}],
  contactIK:{joints:[],allowRootTranslation:true},
});
