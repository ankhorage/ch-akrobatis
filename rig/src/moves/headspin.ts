import { humanoidRig } from '../humanoid.ts';
import { axisAngle, Y, Z } from '../math.ts';
import { defineMotion } from '../motion.ts';

/** Reference Headspin: inverted vertical trunk, wide bent-knee straddle
 * and lifted bent arms, as in the supplied spinning reference.
 * The crown remains the exact pivot and the head is upright on its axis. */
export const headspin=defineMotion(humanoidRig,{
  id:'headspin',
  loop:true,
  basePose:{
    root:{rotation:axisAngle(Z,180)},
    joints:{
      shoulderL:{flexion:35,abduction:85,axialRotation:-22},
      shoulderR:{flexion:35,abduction:85,axialRotation:-22},
      elbowL:{flexion:85},elbowR:{flexion:85},
      forearmL:{pronation:12},forearmR:{pronation:12},
      wristL:{flexion:10},wristR:{flexion:10},
      hipL:{flexion:52,abduction:46},hipR:{flexion:52,abduction:46},
      kneeL:{flexion:88},kneeR:{flexion:88},
      ankleL:{dorsiflexion:-22},ankleR:{dorsiflexion:-22},
    }
  },
  channels:[{kind:'rootRotation',axis:Y,space:'world'}],
  matrix:[[0,0],[.56,360]],
  contacts:[{marker:'crown',target:[0,0,0],from:0,to:.56}],
  contactIK:{joints:[],allowRootTranslation:true},
});

/** Headspin Ball: the compact, hands-held shin pose from the supplied
 * second reference. The torso curls without tilting the crown axis;
 * hands were fitted to the outer shin surfaces using the generic IK.
 * Only the spin loops, not an entry into it. */
export const headspinBall=defineMotion(humanoidRig,{
  id:'headspin-ball',
  loop:true,
  basePose:{
    root:{rotation:axisAngle(Z,180)},
    joints:{
      lumbar:{flexion:25},thorax:{flexion:15},
      neck:{flexion:-35},head:{flexion:-5},
      hipL:{flexion:120,abduction:7},hipR:{flexion:120,abduction:7},
      kneeL:{flexion:112},kneeR:{flexion:112},
      ankleL:{dorsiflexion:-38},ankleR:{dorsiflexion:-38},
      toeL:{extension:-12},toeR:{extension:-12},
      clavicleL:{elevation:-14.9278852,protraction:1.5237672},
      clavicleR:{elevation:-14.9278852,protraction:1.5237672},
      shoulderL:{flexion:27.0048696,abduction:9.91663,axialRotation:-11.1800998},
      shoulderR:{flexion:27.0048696,abduction:9.91663,axialRotation:-11.1800998},
      elbowL:{flexion:91.9143408},elbowR:{flexion:91.9143408},
      forearmL:{pronation:68.7512063},forearmR:{pronation:68.7512063},
      wristL:{flexion:30.6207345,deviation:17.1143884},
      wristR:{flexion:30.6207345,deviation:17.1143884},
    }
  },
  channels:[{kind:'rootRotation',axis:Y,space:'world'}],
  matrix:[[0,0],[.36,360]],
  contacts:[{marker:'crown',target:[0,0,0],from:0,to:.36}],
  contactIK:{joints:[],allowRootTranslation:true},
});

/** Pencil Headspin: straight, nearly closed legs and outstretched arms,
 * matching the vertical silhouette in the supplied reference. */
export const headspinPencil=defineMotion(humanoidRig,{
  id:'headspin-pencil',
  loop:true,
  basePose:{
    root:{rotation:axisAngle(Z,180)},
    joints:{
      shoulderL:{abduction:90},shoulderR:{abduction:90},
      elbowL:{flexion:8},elbowR:{flexion:8},
      hipL:{abduction:-4},hipR:{abduction:-4},
      ankleL:{dorsiflexion:-35},ankleR:{dorsiflexion:-35},
    }
  },
  channels:[{kind:'rootRotation',axis:Y,space:'world'}],
  matrix:[[0,0],[.42,360]],
  contacts:[{marker:'crown',target:[0,0,0],from:0,to:.42}],
  contactIK:{joints:[],allowRootTranslation:true},
});
