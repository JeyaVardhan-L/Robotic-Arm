// The words of the explainer, with the second at which each line is spoken in
// the recording they come from.
export const duration = 57;

export const lines: [number, string][] = [
  [0, 'Put sticks on two motors, and you got a robot arm.'],
  [3.2, 'Well, almost.'],
  [4.6, 'It can barely lift itself.'],
  [6.5, "Motors spin fast, but they're weak."],
  [9, 'So, add gearboxes.'],
  [10.7, 'They trade speed for strength.'],
  [12.7, "Now it's strong, but it has no idea where it is."],
  [16.1, 'So, add encoders.'],
  [17.6, 'They measure the exact angle of every joint.'],
  [20.3, 'Now it knows where it is,'],
  [21.7, 'but it only moves in one flat plane.'],
  [24.3, 'So, add a base that turns,'],
  [26, 'and a wrist with three more joints.'],
  [28, 'Now it can reach a point from almost any angle,'],
  [30.6, "but it can't hold anything."],
  [32.4, 'So, add a gripper.'],
  [33.8, 'Now it can hold things,'],
  [35.1, 'but if the power cuts out, the arm drops.'],
  [37.7, 'So, add brakes that lock every joint.'],
  [40.3, 'Now it stays up, but nothing is telling it what to do.'],
  [43.6, 'So, add a controller.'],
  [45.2, 'You pick where the hand goes,'],
  [46.6, 'and it works out the angle of every joint'],
  [48.8, 'hundreds of times a second.'],
  [50.4, 'Run the cables inside, close the covers,'],
  [52.8, 'and turn it on.'],
  [54, 'Congratulations, you got a robot arm.'],
];
