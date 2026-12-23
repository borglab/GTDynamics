/** The formulation follows the two native GTDynamics IK paths in ik_backend.py. */
export const urdfPaper = {
  abstract: 'We also use the GTDynamics factor graph for inverse kinematics (IK). Given a target position or pose for the tool, GTDynamics estimates the joint coordinates and link poses together. The browser solver varies only the joint coordinates.',
  motivation: 'Several arm configurations may place the tool at the same point. Specifying the tool orientation narrows the choice. When several solutions remain, joint priors favor configurations close to the current one.',
  approach: 'We reuse the pose factors from Arm Physics and add a goal factor for the tool. The diagram shows one joint and the goal for the selected link. Starting from the current configuration, GTDynamics uses Levenberg–Marquardt to minimize the weighted sum of squared errors.',
  graph: 'urdf-pose',
  factors: [
    { id: 'kinematics', name: 'K · Joint geometry', description: 'A PoseFactor relates the parent and child link poses through the joint coordinate. It compares their relative pose with the transform specified by the URDF. Both link frames have their origins at the centers of mass (COM).' },
    { id: 'base', name: 'B · Fixed link', description: 'This factor anchors a fixed link to its rest pose in the world frame. Position-only IK uses a pose prior. Full-pose IK penalizes deviations from the fixed-link constraint.' },
    { id: 'pose', name: 'T · Tool pose', description: 'For a full pose goal, we use the fixed offset between the tool and its supporting link to compute the desired link pose. A pose prior penalizes errors in both rotation and translation.' },
    { id: 'point', name: 'P · Tool position', description: 'For a position goal, a PointGoalFactor compares the tool origin with the target point in world coordinates. The standard deviation is 0.1 mm along each axis. The tool can rotate freely.' },
    { id: 'prior', name: 'Q · Joint prior', description: 'A Gaussian prior favors the joint coordinate at the start of the solve. Its default standard deviation is 0.5 rad for a revolute joint or 0.5 m for a prismatic joint.' },
    { id: 'limit', name: 'L · Joint limits', description: 'In full-pose IK, the penalty begins 0.04 rad or 0.04 m inside each URDF limit. A finite penalty still allows violations. The position-only graph omits this factor.' },
  ],
  discussion: 'The app computes the displayed tool pose by applying forward kinematics to the returned joint coordinates. This pose can differ from the one estimated in the graph because the solver can trade a small error in joint geometry for a closer fit to the target. The reported tool error measures what the robot achieves at those joint coordinates.',
  next: 'contact-labels', nextTitle: 'Contact Labels',
};
