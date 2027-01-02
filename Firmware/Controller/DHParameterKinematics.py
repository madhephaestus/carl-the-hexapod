"""Motor-only Bowler chain FK and explicitly bounded IK support."""
import math
from DHLink import DHLink
from AbstractLink import number
from TransformNR import TransformNR
from DefaultDhSolver import scriptJavaIKModel


class DHParameterKinematics:
    def __init__(self, limb, links):
        if len(limb['links']) != len(limb['dh']) or not limb['links']:
            raise ValueError('Invalid limb chain')
        self.tip = TransformNR(matrix=limb['tip_transform']) if 'tip_transform' in limb else TransformNR()
        self.links = [links[name] for name in limb['links']]
        self.chain = [DHLink(dh, link.config['kind']) for dh, link in zip(limb['dh'], self.links)]
        self.solver = limb['solver']

    def getChainInFrame(self, joints, frame):
        if len(joints) != len(self.chain):
            raise ValueError('Wrong joint vector length')
        result, poses = frame, []
        for dh, value in zip(self.chain, joints):
            number(value)
            result = result.times(dh.DhStep(math.radians(value) if dh.kind == 'revolute' else value))
            poses.append(result)
        return poses

    def forwardKinematics(self, joints):
        return self.getChainInFrame(joints, TransformNR())[-1].times(self.tip)

    def inverseKinematics(self, target, joints):
        if self.solver != 'default_dh':
            raise ValueError('Unsupported dynamic solver')
        result = scriptJavaIKModel().inverseKinematics(target.times(self.tip.inverse()), joints, self.chain)
        for link, value in zip(self.links, result):
            link.toLinkUnits(value)
        return result
