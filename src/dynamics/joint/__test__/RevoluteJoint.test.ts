/* eslint-disable @typescript-eslint/no-unused-expressions */
import Ajv from "ajv";
import { describe, it, expect } from "vitest";

import { Vec2 } from "../../../common/Vec2";
import { BoxShape } from "../../../collision/shape/BoxShape";
import { Serializer } from "../../../serializer";
import schema from "../../../serializer/schema.json";
import { World } from "../../World";
import { Body } from "../../Body";

import { RevoluteJoint, RevoluteJointOpt } from "../RevoluteJoint";

/**
 * The roller shade: a static axle at (0, 0) and a dynamic rod whose centre is
 * at (1, 0). The shutter slat (half length 1, half thickness 0.1) is centred at
 * the rod's local (-1, 0), so it covers the axle. Density 1 gives the rod mass
 * 0.4 and inertia 0.5346666666666666 about the axle. No gravity.
 *
 * The motor winds the rod up at motorSpeed 2 with maxMotorTorque 8. Without the
 * pawl the motor can also wind it back down; with the pawl, the largest joint
 * angle reached is held, so reversing the motor stops on that angle and a new
 * forward run can still climb past it.
 */
function makeShade(options: Partial<RevoluteJointOpt> = {}) {
  const world = new World({ gravity: new Vec2(0, 0) });

  const axle = world.createBody({ type: "static", position: new Vec2(0, 0) });

  const rod = world.createBody({ type: "dynamic", position: new Vec2(1, 0) });
  rod.createFixture(new BoxShape(1, 0.1, new Vec2(-1, 0)), { density: 1 });

  const joint = new RevoluteJoint({
    bodyA: axle,
    bodyB: rod,
    localAnchorA: new Vec2(0, 0),
    localAnchorB: new Vec2(-1, 0),
    enableMotor: true,
    motorSpeed: 2,
    maxMotorTorque: 8,
    enablePawl: true,
    ...options,
  });
  world.createJoint(joint);

  return { world, axle, rod, joint };
}

function closeTo(value: number, expected: number, digits = 12) {
  expect(value).closeTo(expected, 10 ** -digits);
}

describe("RevoluteJoint pawl", function (): void {
  it("reports the shade's mass and inertia", function (): void {
    const { rod } = makeShade();
    expect(rod.getMass()).closeTo(0.4, 1e-15);
    expect(rod.getInertia()).closeTo(0.5346666666666666, 1e-15);
  });

  it("stops on the reached angle when the motor reverses (1/60 s beats)", function (): void {
    const { world, rod, joint } = makeShade();
    const h = 1 / 60;

    for (let n = 1; n <= 60; n++) world.step(h);
    closeTo(joint.getJointAngle(), 1.982838283828386, 13);
    closeTo(joint.getJointSpeed(), 2, 12);

    // reverse the motor
    joint.setMotorSpeed(-2);

    world.step(h); // 61
    closeTo(joint.getJointAngle(), 1.999669966996703, 13);
    closeTo(joint.getJointSpeed(), 1.009900990099009, 12);

    for (let n = 62; n <= 90; n++) world.step(h);
    closeTo(joint.getJointAngle(), 2, 14);
    closeTo(joint.getJointSpeed(), 0, 12);
    expect(rod.isAwake()).to.be.true;

    for (let n = 91; n <= 120; n++) world.step(h);
    closeTo(joint.getJointAngle(), 2, 14);
    closeTo(joint.getJointSpeed(), 0, 12);
    expect(rod.isAwake()).to.be.false;
  });

  it("climbs past the held angle when the motor turns forward again", function (): void {
    const { world, joint } = makeShade();
    const h = 1 / 60;

    for (let n = 1; n <= 60; n++) world.step(h);
    joint.setMotorSpeed(-2);
    for (let n = 61; n <= 120; n++) world.step(h);

    joint.setMotorSpeed(2);
    for (let n = 121; n <= 150; n++) world.step(h);
    closeTo(joint.getJointAngle(), 2.982838283828383, 13);
    closeTo(joint.getJointSpeed(), 2, 12);

    joint.setMotorSpeed(-2);
    for (let n = 151; n <= 180; n++) world.step(h);
    closeTo(joint.getJointAngle(), 3, 14);
    closeTo(joint.getJointSpeed(), 0, 12);
    expect(joint.getPawlAngle()).closeTo(3, 14);
  });

  it("keeps winding forward if the motor never reverses", function (): void {
    const { world, rod, joint } = makeShade();
    const h = 1 / 60;

    for (let n = 1; n <= 120; n++) world.step(h);
    closeTo(joint.getJointAngle(), 3.982838283828379, 12);
    closeTo(joint.getJointSpeed(), 2, 12);
    expect(rod.isAwake()).to.be.true;
  });

  it("does not move from the start when the motor runs in reverse", function (): void {
    const { world, rod, joint } = makeShade({ motorSpeed: -2 });
    const h = 1 / 60;

    for (let n = 1; n <= 60; n++) world.step(h);
    closeTo(joint.getJointAngle(), 0, 15);
    closeTo(joint.getJointSpeed(), 0, 15);
    expect(rod.isAwake()).to.be.false;
  });

  it("follows the same path with 1/30 s beats", function (): void {
    const { world, rod, joint } = makeShade();
    const h = 1 / 30;

    for (let n = 1; n <= 30; n++) world.step(h);
    closeTo(joint.getJointAngle(), 1.999339933993399, 13);
    closeTo(joint.getJointSpeed(), 2, 12);

    joint.setMotorSpeed(-2);
    for (let n = 31; n <= 60; n++) world.step(h);
    closeTo(joint.getJointAngle(), 2, 14);
    closeTo(joint.getJointSpeed(), 0, 12);
    expect(rod.isAwake()).to.be.false;
  });

  it("keeps the pawl after the work order is saved and opened", function (): void {
    const { world, axle, rod } = makeShade();
    const h = 1 / 60;

    // step 150 of the forward/reverse/forward sequence above
    for (let n = 1; n <= 60; n++) world.step(h);
    const jointOf = () => world.getJointList() as RevoluteJoint;
    jointOf().setMotorSpeed(-2);
    for (let n = 61; n <= 120; n++) world.step(h);
    jointOf().setMotorSpeed(2);
    for (let n = 121; n <= 150; n++) world.step(h);

    expect(jointOf().getJointAngle()).closeTo(2.982838283828383, 1e-13);
    expect(axle.getUserData()).to.equal(null);
    expect(rod.getUserData()).to.equal(null);

    const ledger = Serializer.toJson(world);

    // the archive format check accepts a work order with the pawl
    const ajv = new Ajv();
    const validate = ajv.compile(schema);
    expect(validate(ledger)).to.be.true;

    const restoredWorld = Serializer.fromJson(ledger);
    let restoredRod: Body | null = null;
    let restoredAxle: Body | null = null;
    for (let body = restoredWorld.getBodyList(); body; body = body.getNext()) {
      if (body.isDynamic()) restoredRod = body;
      else restoredAxle = body;
    }
    let restoredJoint: RevoluteJoint | null = null;
    for (let joint = restoredWorld.getJointList(); joint; joint = joint.getNext()) {
      restoredJoint = joint as RevoluteJoint;
    }

    expect(restoredJoint).to.not.equal(null);
    expect(restoredJoint!.isPawlEnabled()).to.be.true;
    expect(restoredJoint!.getJointAngle()).closeTo(2.982838283828383, 1e-13);
    expect(restoredJoint!.getPawlAngle()).closeTo(2.9495049504950495, 1e-13);

    // nothing extra is attached to the axle or the rod
    expect(restoredAxle!.getUserData()).to.equal(null);
    expect(restoredRod!.getUserData()).to.equal(null);
    expect(restoredRod!.getMass()).to.be.closeTo(0.4, 1e-15);
    expect(restoredRod!.getInertia()).to.be.closeTo(0.5346666666666666, 1e-15);

    // reversing after the work order stops again on the held angle
    restoredJoint!.setMotorSpeed(-2);
    for (let n = 151; n <= 180; n++) restoredWorld.step(h);
    closeTo(restoredJoint!.getJointAngle(), 3, 14);
    closeTo(restoredJoint!.getJointSpeed(), 0, 12);
  });

  it("accepts the pawl spellings and setters", function (): void {
    const { joint } = makeShade();
    expect(joint.isPawlEnabled()).to.be.true;
    expect(joint.getPawlAngle()).to.equal(0);

    expect(joint.isRatchetEnabled()).to.be.true;
    joint.enablePawl(false);
    expect(joint.isPawlEnabled()).to.be.false;
    joint.enableRatchet(true);
    expect(joint.isRatchetEnabled()).to.be.true;

    joint.setPawlAngle(1.25);
    expect(joint.getPawlAngle()).to.equal(1.25);
    joint.setRatchetAngle(0.5);
    expect(joint.getRatchetAngle()).to.equal(0.5);

    const { joint: aliasJoint } = makeShade({ pawl: true, ratchetAngle: 0.75 });
    expect(aliasJoint.isPawlEnabled()).to.be.true;
    expect(aliasJoint.getPawlAngle()).to.equal(0.75);

    const { joint: reverseAlias } = makeShade({ enableRatchet: true, oneWayAngle: -0.25 });
    expect(reverseAlias.isPawlEnabled()).to.be.true;
    expect(reverseAlias.getPawlAngle()).to.equal(-0.25);
  });
});
