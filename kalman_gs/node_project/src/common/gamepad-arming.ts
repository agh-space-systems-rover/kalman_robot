import { audioLoop } from '../indicators/interstellar';
import { GamepadInput } from './gamepad-compat';
import { readGamepads } from './gamepads';
import { ros } from './ros';
import { ArmFkCommand } from './ros-interfaces';
import { Topic } from 'roslib';

const RATE = 20.0;
const GRIPPER_VEL_SCALE = 500; // 200 * 0.1 deg/s = 20.0 deg/s
const GRIPPER_STOP_REPEATS = 2;

enum AxisType {
  AXIS,
  TWO_BUTTONS,
  TWO_AXES
}

interface AxisInput {
  axisId: GamepadInput;
}

interface TwoAxesInput {
  positiveAxisId: GamepadInput;
  negativeAxisId: GamepadInput;
}

interface TwoButtonsInput {
  positiveButtonId: GamepadInput;
  negativeButtonId: GamepadInput;
}

type MappingFunction = (input: number) => number;

type JointBind = {
  type: AxisType;
  input: AxisInput | TwoAxesInput | TwoButtonsInput;
  mapping: MappingFunction;
};

type JointMapping = {
  joint_1: JointBind;
  joint_2: JointBind;
  joint_3: JointBind;
  joint_4: JointBind;
  joint_5: JointBind;
  joint_6: JointBind;
  gripper: JointBind;
};

const noMapping: MappingFunction = (input) => input;
const invertedMapping: MappingFunction = (input) => -input;

const jointInputMapping: JointMapping = {
  joint_1: {
    type: AxisType.AXIS,
    input: { axisId: 'left-x' },
    mapping: noMapping
  },
  joint_2: {
    type: AxisType.AXIS,
    input: { axisId: 'left-y' },
    mapping: noMapping
  },
  joint_3: {
    type: AxisType.AXIS,
    input: { axisId: 'right-y' },
    mapping: noMapping
  },
  joint_4: {
    type: AxisType.AXIS,
    input: { axisId: 'right-x' },
    mapping: noMapping
  },
  joint_5: {
    type: AxisType.TWO_BUTTONS,
    input: { positiveButtonId: 'dpad-up', negativeButtonId: 'dpad-down' },
    mapping: noMapping
  },
  joint_6: {
    type: AxisType.TWO_AXES,
    input: { positiveAxisId: 'right-trigger', negativeAxisId: 'left-trigger' },
    mapping: noMapping
  },
  gripper: {
    type: AxisType.TWO_BUTTONS,
    input: { positiveButtonId: 'y-button', negativeButtonId: 'a-button' },
    mapping: noMapping
  }
};

function translateGamepadToCommand({ type, input, mapping }: JointBind) {
  switch (type) {
    case AxisType.AXIS:
      if (!('axisId' in input)) {
        return 0;
      }
      return mapping(readGamepads(input.axisId, 'arm'));

    case AxisType.TWO_AXES:
      if (!('positiveAxisId' in input && 'negativeAxisId' in input)) {
        return 0;
      }
      return mapping(readGamepads(input.positiveAxisId, 'arm') - readGamepads(input.negativeAxisId, 'arm'));
    case AxisType.TWO_BUTTONS:
      if (!('positiveButtonId' in input && 'negativeButtonId' in input)) {
        return 0;
      }
      return mapping(readGamepads(input.positiveButtonId, 'arm') - readGamepads(input.negativeButtonId, 'arm'));
  }
}

function computeGripperDualVelocity(gripperInput: number, l1Pressed: boolean, r1Pressed: boolean): [number, number] {
  const vel = Math.round(gripperInput * GRIPPER_VEL_SCALE);
  if (vel === 0) {
    return [0, 0];
  }

  if (l1Pressed && r1Pressed) {
    return [vel, -vel];
  }
  if (l1Pressed) {
    return [0, vel];
  }
  if (r1Pressed) {
    return [vel, 0];
  }
  return [vel, vel];
}

let previousArmButtons = new Map<GamepadInput, number>();
let dpadLeftDown = false;

export let armJointsLocks = {
  'joint_1': false,
  'joint_2': false,
  'joint_3': false,
  'joint_4': false,
  'joint_5': false,
  'joint_6': false
};

export function toggleArmJointLock(axis: keyof typeof armJointsLocks) {
  armJointsLocks[axis] = !armJointsLocks[axis];
  window.dispatchEvent(new Event('arm-joint-lock-update'));
}

export let currentAxisLockFocus = 1;

function resetLockedJoints(msg: ArmFkCommand) {
  for (const axis of Object.keys(armJointsLocks) as Array<keyof typeof armJointsLocks>) {
    if (armJointsLocks[axis]) {
      (msg as any)[axis] = 0;
    }
  }

  return msg;
}

let armInputInterval: ReturnType<typeof setInterval> | undefined;

window.addEventListener('ros-connect', () => {
  if (armInputInterval !== undefined) {
    clearInterval(armInputInterval);
  }

  const fkTopic = new Topic<ArmFkCommand>({
    ros: ros,
    name: '/station/arm/fk/command',
    messageType: 'kalman_interfaces/ArmFkCommand'
  });

  const gripperVelDualTopic = new Topic({
    ros: ros,
    name: '/gripper/command_velocity_dual',
    messageType: 'std_msgs/Int16MultiArray'
  });

  const fastclickTopic = new Topic({
    ros: ros,
    name: '/fastclick',
    messageType: 'std_msgs/UInt8'
  });

  let wasGripperMoving = false;
  let pendingStopFrames = 0;

  armInputInterval = setInterval(() => {
    const gripperGripperInput = translateGamepadToCommand(jointInputMapping.gripper);
    const l1Pressed = readGamepads('left-shoulder', 'arm') > 0.5;
    const r1Pressed = readGamepads('right-shoulder', 'arm') > 0.5;

    let msg: ArmFkCommand = {
      joint_1: translateGamepadToCommand(jointInputMapping.joint_1),
      joint_2: translateGamepadToCommand(jointInputMapping.joint_2),
      joint_3: translateGamepadToCommand(jointInputMapping.joint_3),
      joint_4: translateGamepadToCommand(jointInputMapping.joint_4),
      joint_5: translateGamepadToCommand(jointInputMapping.joint_5),
      joint_6: translateGamepadToCommand(jointInputMapping.joint_6),
      gripper: 0
    };

    const [upperVel, lowerVel] = computeGripperDualVelocity(gripperGripperInput, l1Pressed, r1Pressed);
    const isGripperMoving = upperVel !== 0 || lowerVel !== 0;

    if (isGripperMoving) {
      pendingStopFrames = 0;
      gripperVelDualTopic.publish({ data: [upperVel, lowerVel] });
    } else {
      if (wasGripperMoving) {
        pendingStopFrames = GRIPPER_STOP_REPEATS;
      }
      if (pendingStopFrames > 0) {
        gripperVelDualTopic.publish({ data: [0, 0] });
        pendingStopFrames--;
      }
    }

    wasGripperMoving = isGripperMoving;

    if (gripperGripperInput === 0) {
      if (r1Pressed && (previousArmButtons.get('right-shoulder') ?? 0) <= 0.5) {
        currentAxisLockFocus = (currentAxisLockFocus % 6) + 1;
      }
      if (l1Pressed && (previousArmButtons.get('left-shoulder') ?? 0) <= 0.5) {
        currentAxisLockFocus = ((currentAxisLockFocus + 4) % 6) + 1;
      }
    }

    if (readGamepads('x-button', 'arm') > 0.5 && (previousArmButtons.get('x-button') ?? 0) <= 0.5) {
      fastclickTopic.publish({ data: 0 });
    }
    if (readGamepads('b-button', 'arm') > 0.5 && (previousArmButtons.get('b-button') ?? 0) <= 0.5) {
      fastclickTopic.publish({ data: 255 });
    }

    previousArmButtons.set('right-shoulder', readGamepads('right-shoulder', 'arm'));
    previousArmButtons.set('left-shoulder', readGamepads('left-shoulder', 'arm'));
    previousArmButtons.set('x-button', readGamepads('x-button', 'arm'));
    previousArmButtons.set('b-button', readGamepads('b-button', 'arm'));

    msg = resetLockedJoints(msg);
    fkTopic.publish(msg);

    // Extra stupid feature for ARCh 2025
    if (readGamepads('dpad-left', 'arm') == 1 && !dpadLeftDown) {
      audioLoop.togglePlayback();
    }
    dpadLeftDown = readGamepads('dpad-left', 'arm') > 0.5;
  }, 1000 / RATE);
});
