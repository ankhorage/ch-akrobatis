import { humanoidRig } from '../humanoid.ts';
import { axisAngle, Y, Z } from '../math.ts';
import { defineMotion } from '../motion.ts';

/** One complete, continuously repeatable crown-supported revolution.
 * The authored asymmetric silhouette is kept fixed; animated root translation
 * is solved from the crown contact, not hard-coded to mascot proportions. */
export const headspin = defineMotion(humanoidRig,{
  id:'headspin',
  loop:true,
  basePose:{
    root:{rotation:axisAngle(Z,180)},
    joints:{
      hipL:{flexion:40,abduction:35},
      kneeL:{flexion:100},
      hipR:{flexion:8,abduction:27},
      kneeR:{flexion:12},
      shoulderL:{abduction:85,flexion:12},
      elbowL:{flexion:65},
      shoulderR:{abduction:75,flexion:15},
      elbowR:{flexion:85},
    }
  },
  channels:[{kind:'rootRotation',axis:Y,space:'world'}],
  matrix:[[0,0],[1.2,360]],
  contacts:[{marker:'crown',target:[0,0,0],from:0,to:1.2}],
  contactIK:{joints:[],allowRootTranslation:true},
});
