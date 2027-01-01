"""Tick-driven motor port of SmallKat/Bowler/DynamicWalking.groovy.

No worker, physics, CAD, or IMU device is created; callers supply monotonic
milliseconds and optional IMU samples. Commands replace the pending command
and are consumed at cycle boundaries, as in the Groovy cachedNewPose slot.
"""
import math
from TransformNR import TransformNR
from AbstractLink import number
from WalkingMath import angles, copy_transform, java_round, rotation, scale_transform
from WalkingLeg import WalkingLeg


class DynamicWalking:
    def __init__(self, config, chains_by_limb_name, on_joints,
                 initial_joints=None, now_ms=0):
        self.on_joints = on_joints
        self.config = config
        self.chains = chains_by_limb_name
        self.robot_to_fiducial = TransformNR(matrix=config['robot_to_fiducial'])
        self.global_pose = TransformNR(matrix=config['fiducial_to_global'])
        self.global_motion = copy_transform(self.global_pose)
        settings = config.get('walking', {})
        self.step_height = settings.get('step_over_height', 5)
        self.step_over_time = settings.get('step_over_time_ms', 200)
        self.cycle_max = settings.get('step_cycle_time_ms', 1000)
        self.group_count = settings.get('group_count', 2)
        self.minimum_displacement = settings.get('min_body_displacement', 15)
        self.walking_timeout = settings.get('walking_timeout_ms', 2000)
        self.standard_angle = settings.get('standard_head_tail_angle', -20)
        self.pan_offset = settings.get('static_pan_offset', 10)
        self.coriolis_gain = settings.get('coriolis_gain', 1)
        self.head_stable = settings.get('head_stable', False)
        if type(self.group_count) is not int or self.group_count < 1:
            raise ValueError('At least one gait group is required')
        if self.step_over_time <= 0 or self.cycle_max <= 0 or self.walking_timeout <= 0:
            raise ValueError('Walking times must be positive')
        initial = {} if initial_joints is None else initial_joints
        self.limbs = [WalkingLeg(self, limb, chains_by_limb_name[limb['name']],
                                initial.get(limb['name'], [0]*len(limb['links'])))
                      for limb in config['limbs']]
        self.legs = [limb for limb in self.limbs if limb.config.get('role') == 'leg']
        if not self.legs:
            raise ValueError('Walking requires configured leg limbs')
        self.groups = [[] for _ in range(self.group_count)]
        diagonal = self.group_count == 2 and len(self.legs) != 2 and (len(self.legs)//2) % 2 == 0
        cx = sum(limb.mount.getX() for limb in self.limbs)/len(self.limbs)
        cy = sum(limb.mount.getY() for limb in self.limbs)/len(self.limbs)
        for index, leg in enumerate(self.legs):
            group = index % self.group_count
            if diagonal:
                group = 0 if (leg.mount.getX() >= cx) == (leg.mount.getY() >= cy) else 1
            self.groups[group].append(leg)
        self.active_group = 0
        self._select_group(0)
        self.state = 'Rising'
        self.lifecycle = 'idle'
        self.pending = None
        self.new_pose = TransformNR()
        self.cycle_time = self.cycle_max
        self.command_ms = 0
        self.cycle_start = now_ms
        self.reset_time = now_ms
        self.last_loop = now_ms
        self.last_imu = now_ms
        self.last_now = now_ms
        self.coriolis_index = 0
        self.coriolis_last = 0
        self.reset_index = 0
        self.reset_phase = 'lift'
        self.reset_due = now_ms
        self.timed_out = False

    def _clock(self, now_ms):
        if number(now_ms) < self.last_now:
            raise ValueError('Walking clock must be finite and monotonic')
        self.last_now = now_ms

    def _select_group(self, start):
        for offset in range(self.group_count):
            index = (start+offset) % self.group_count
            if self.groups[index]:
                self.active_group = index
                return

    def getUpLegs(self):
        return self.groups[self.active_group]

    def getDownLegs(self):
        up = self.getUpLegs()
        return [leg for leg in self.legs if leg not in up]

    def dynamicHome(self, leg):
        return leg.calcHome()

    def groundHeight(self, leg):
        return self.dynamicHome(leg).getZ()

    def getDisplacementIncrement(self, leg, motion):
        local = leg.chain.forwardKinematics(leg.start)
        foot = leg.forwardOffset(local)
        target = self.global_motion.times(motion).times(leg.mount).times(local)
        return foot.getX()-target.getX(), foot.getY()-target.getY(), foot

    def getMaximumDisplacement(self, motion):
        return max(math.sqrt(dx*dx+dy*dy) for dx, dy, _ in
                   (self.getDisplacementIncrement(leg, motion) for leg in self.legs))

    def compute(self, leg, percentage, motion):
        dx, dy, foot = self.getDisplacementIncrement(leg, motion)
        foot.matrix[0][3] += dx*percentage
        foot.matrix[1][3] += dy*percentage
        foot.matrix[2][3] = self.groundHeight(leg)
        return foot

    def newPosePossible(self, motion):
        for leg in self.legs:
            old = leg.start
            leg.start = leg.calcForward(self.dynamicHome(leg))
            try:
                for direction in (motion, motion.inverse()):
                    target = self.compute(leg, self.group_count-1, direction)
                    if not leg.checkTaskSpaceTransform(target):
                        return False
                    target.matrix[2][3] = self.groundHeight(leg)+self.step_height
                    if not leg.checkTaskSpaceTransform(target):
                        return False
            finally:
                leg.start = old
        return True

    def computeUpdatePose(self):
        if self.pending is None:
            return
        incoming, seconds = self.pending
        self.pending = None
        tilt, azimuth, elevation = angles(incoming)
        _, global_azimuth, _ = angles(self.global_pose)
        self.global_pose = rotation(tilt, global_azimuth, elevation,
                                    self.global_pose.getX(), self.global_pose.getY(), self.global_pose.getZ())
        self.global_motion = copy_transform(self.global_pose)
        motion = rotation(0, azimuth, 0, incoming.getX(), incoming.getY(), incoming.getZ())
        percent = 1.0
        self.cycle_time = java_round(seconds*1000)
        if self.cycle_time < self.step_over_time:
            percent = self.step_over_time/self.cycle_time
        try:
            self.new_pose = scale_transform(motion, percent)
            self.cycle_time = java_round(seconds*percent*1000)
            minimum = self.minimum_displacement/max(1, self.group_count-1)
            while not self.newPosePossible(self.new_pose) and percent > .05 and self.cycle_time < self.step_over_time:
                percent -= .1
                self.new_pose = scale_transform(motion, percent)
                self.cycle_time = java_round(seconds*percent*1000)
            while self.newPosePossible(self.new_pose) and self.cycle_time < self.step_over_time:
                percent += .1
                self.new_pose = scale_transform(motion, percent)
                self.cycle_time = java_round(seconds*percent*1000)
            while self.getMaximumDisplacement(self.new_pose) < minimum and self.cycle_time < self.cycle_max and self.newPosePossible(self.new_pose):
                percent += .75
                self.cycle_time = java_round(seconds*percent*1000)
                self.new_pose = scale_transform(motion, percent)
            while not self.newPosePossible(self.new_pose) and percent > .01:
                percent -= .1
                self.new_pose = scale_transform(motion, percent)
                self.cycle_time = self.step_over_time
        except ValueError:
            self.new_pose = TransformNR()
        if not self.newPosePossible(self.new_pose):
            self.new_pose = TransformNR()
        self.command_ms = java_round(seconds*percent*990)

    def DriveArc(self, transform_or_matrix, seconds, now_ms):
        self._clock(now_ms)
        if self.lifecycle == 'disconnected':
            raise RuntimeError('Walking controller is disconnected')
        if java_round(number(seconds)*1000) < 1:
            raise ValueError('DriveArc duration must round to at least one millisecond')
        motion = copy_transform(transform_or_matrix)
        for row in motion.matrix:
            for value in row:
                number(value)
        angles(motion)
        self.pending = (motion, seconds)
        self.reset_time = now_ms
        if self.lifecycle == 'idle':
            self._initialize(now_ms)

    def _initialize(self, now_ms):
        for leg in self.legs:
            leg.start = list(leg.joints)
        self.computeUpdatePose()
        self.lifecycle = 'walking'
        self.state = 'Rising'
        self._select_group(0)
        self.cycle_start = now_ms
        self.last_loop = now_ms

    def drive_velocity(self, vx_mm_s, vy_mm_s, yaw_deg_s, seconds, now_ms):
        """Explicit firmware adapter; Groovy's two DriveVelocity methods are no-ops."""
        self.DriveArc(rotation(0, yaw_deg_s*seconds, 0, vx_mm_s*seconds, vy_mm_s*seconds), seconds, now_ms)

    def DriveVelocityStraight(self, *args):
        pass

    def DriveVelocityArc(self, *args):
        pass

    def _phase_target(self, leg, phase, fraction):
        motion = TransformNR() if self.timed_out else self.new_pose
        inverse = TransformNR() if self.timed_out else self.new_pose.inverse()
        if phase == 'Rising':
            target = self.compute(leg, fraction, motion)
            height = self.step_height*fraction
        elif phase == 'ToHome':
            current = self.compute(leg, 0, motion)
            target = self.dynamicHome(leg)
            target.matrix[0][3] -= (target.getX()-current.getX())*(1-fraction)
            target.matrix[1][3] -= (target.getY()-current.getY())*(1-fraction)
            height = self.step_height
        elif phase == 'ToNewTarget':
            target = self.compute(leg, fraction*self.group_count, inverse)
            height = self.step_height
        else:
            target = self.compute(leg, fraction, motion)
            height = self.step_height*(1-fraction)
        target.matrix[2][3] = self.groundHeight(leg)+height
        return target

    def walkingCycle(self, now_ms):
        # Snapshot the group; all members receive the same phase transition;
        up, down = list(self.getUpLegs()), self.getDownLegs()
        percentage = (now_ms-self.cycle_start)/self.cycle_time
        phases = ('Rising', 'ToHome', 'ToNewTarget', 'Falling')
        index = phases.index(self.state)
        while index < 3 and percentage > (index+1)/4:
            for leg in up:
                leg.start = leg.calcForward(self._phase_target(leg, phases[index], 1))
            index += 1
        self.state = phases[index]
        fraction = min(1, (percentage-index/4)*4)
        for leg in up:
            leg.send_checked(self._phase_target(leg, self.state, fraction))
        for leg in down:
            if not self.timed_out:
                leg.send_checked(self.compute(leg, percentage, self.new_pose))
        if self.state == 'Falling' and percentage >= 1:
            for leg in self.legs:
                leg.start = list(leg.joints)
            self.state = 'Rising'
            self.cycle_start = now_ms
            self._select_group((self.active_group+1) % self.group_count)
            self.computeUpdatePose()

    def tick(self, now_ms):
        self._clock(now_ms)
        if self.lifecycle in ('idle', 'disconnected'):
            return
        if self.lifecycle == 'resetting':
            self._reset_tick(now_ms)
            return
        self.timed_out = now_ms-self.reset_time > self.command_ms
        if now_ms-self.last_loop > 5:
            self.last_loop = now_ms
            self.walkingCycle(now_ms)
        if now_ms-self.reset_time > self.walking_timeout:
            self.lifecycle = 'resetting'
            self.reset_index = 0
            self.reset_phase = 'lift'
            self.reset_due = now_ms
            self._head_tail(self.standard_angle, 0)
            self.coriolis_index = 0
            self._reset_tick(now_ms)

    def _reset_tick(self, now_ms):
        if now_ms < self.reset_due:
            return
        leg = self.legs[self.reset_index]
        if self.reset_phase == 'settle':
            leg.start = list(leg.joints)
            self.reset_index += 1
            if self.reset_index == len(self.legs):
                self.lifecycle = 'idle'
                if self.pending is not None:
                    self._initialize(now_ms)
                return
            leg = self.legs[self.reset_index]
            self.reset_phase = 'lift'
        target = self.dynamicHome(leg)
        target.matrix[2][3] = self.groundHeight(leg)+(self.step_height if self.reset_phase == 'lift' else 0)
        leg.send_checked(target)
        self.reset_phase = 'lower' if self.reset_phase == 'lift' else 'settle'
        self.reset_due = now_ms+self.step_over_time

    def pose(self, transform):
        if self.lifecycle == 'disconnected':
            raise RuntimeError('Walking controller is disconnected')
        self.global_pose = copy_transform(transform)
        for leg in self.legs:
            leg.send_checked(self.compute(leg, 1, TransformNR()))

    def _head_tail(self, tilt, pan):
        for limb in self.limbs:
            if limb.name not in ('Head', 'Tail') or len(limb.joints) < 2:
                continue
            values = list(limb.joints)
            values[:2] = [tilt, pan]
            try:
                for link, value in zip(limb.chain.links, values):
                    link.toLinkUnits(value)
            except ValueError:
                continue
            self.on_joints(limb.name, values)
            limb.joints = values

    def updateDynamics(self, update_dict, now_ms):
        self._clock(now_ms)
        if self.lifecycle != 'walking' or now_ms-self.reset_time > self.walking_timeout or now_ms-self.last_imu <= 10:
            return
        self.last_imu = now_ms
        # The source tests xAcceleration three times; retain its actual gate;
        velocity = max(-10, min(10, update_dict.get('rotyAcceleration', 0))) if abs(update_dict.get('xAcceleration', 0)) > 0 else 0
        percentage = (now_ms-self.cycle_start)/self.cycle_time
        pan = math.sin(percentage*math.pi)*self.pan_offset*(1 if self.active_group % 2 == 0 else -1)
        bob = math.cos(percentage*math.pi-math.pi/2)*self.standard_angle/2+self.standard_angle/2
        for limb in self.limbs:
            angle = math.radians(self.coriolis_index*10)
            tilt = bob+velocity*math.sin(angle)*self.coriolis_gain
            computed_pan = pan+velocity*math.cos(angle)*self.coriolis_gain
            if now_ms-self.coriolis_last > 10/36:
                self.coriolis_last = now_ms
                self.coriolis_index = (self.coriolis_index+(1 if velocity > 0 else -1)) % 36
            if limb.name not in ('Head', 'Tail') or len(limb.joints) < 2:
                continue
            values = list(limb.joints)
            values[:2] = [self.standard_angle, 0] if limb.name == 'Head' and self.head_stable else [tilt, computed_pan]
            try:
                for link, value in zip(limb.chain.links, values):
                    link.toLinkUnits(value)
            except ValueError:
                continue
            self.on_joints(limb.name, values)
            limb.joints = values

    def disconnect(self):
        self.lifecycle = 'disconnected'
        self.pending = None
