import XCTest
import RoverNav
@testable import PhroverKit

final class FollowObstacleSteeringTests: XCTestCase {
    func testUrgencyRisesAsLeftFlankClosesFromLoggedApproach() throws {
        let approach: [(gap: Double, forward: Double)] = [(0.18, 1.02), (0.26, 0.70), (0.22, 0.54), (0.10, 0.34)]
        var previous = 0.0
        for step in approach.dropFirst() {
            let steering = try XCTUnwrap(FollowObstacleSteering.assess([.init(side: .left, gap: step.gap, forward: step.forward)]))
            XCTAssertEqual(steering.side, .left)
            XCTAssertGreaterThan(steering.urgency, previous)
            previous = steering.urgency
        }
        let first = try XCTUnwrap(FollowObstacleSteering.assess([.init(side: .left, gap: 0.18, forward: 1.02)]))
        XCTAssertLessThan(first.innerRatio(boost: 0), FollowObstacleSteering.gentlestRatio - 0.1)
        XCTAssertLessThan(previous, 1 + 1e-9)
    }

    func testIgnoresDistantOrWideFlanksAndBalancedPassages() {
        XCTAssertNil(FollowObstacleSteering.assess([.init(side: .left, gap: 0.1, forward: 1.5)]))
        XCTAssertNil(FollowObstacleSteering.assess([.init(side: .right, gap: 0.6, forward: 0.4)]))
        XCTAssertNil(FollowObstacleSteering.assess([.init(side: .left, gap: 0.1, forward: 0.5),
                                                     .init(side: .right, gap: 0.12, forward: 0.5)]))
        XCTAssertNil(FollowObstacleSteering.assess([]))
    }

    func testEscapeAlwaysTurnsAwayWithinSlowArcEnvelope() {
        for side in [DepthObstacleSide.left, .right] {
            for urgency in stride(from: 0.1, through: 1.0, by: 0.1) {
                for boost in [0.0, 0.5, 1.0] {
                    let steering = FollowObstacleSteering(side: side, urgency: urgency)
                    for requested in [WheelCommand(left: 0.35, right: 0.27), WheelCommand(left: 0.27, right: 0.35),
                                      WheelCommand(left: 0.12, right: 0.12), WheelCommand(left: 0.09, right: 0.12)] {
                        let command = steering.enforce(requested, boost: boost)
                        XCTAssertTrue(FollowPursuitDriver.isSlowObstacleArc(command), "\(side) \(urgency) \(command)")
                        if side == .left { XCTAssertGreaterThan(command.left, command.right) }
                        else { XCTAssertGreaterThan(command.right, command.left) }
                    }
                }
            }
        }
    }

    func testEnforceKeepsSharperRequestedEscapeAndPassesNonForwardCommands() {
        let steering = FollowObstacleSteering(side: .left, urgency: 0.2)
        let sharp = steering.enforce(.init(left: 0.12, right: 0.03), boost: 0)
        XCTAssertEqual(sharp.right / sharp.left, 0.25, accuracy: 1e-9)
        let spin = WheelCommand(left: -0.25, right: 0.25)
        XCTAssertEqual(steering.enforce(spin, boost: 0), spin)
    }

    func testCloserFlankAndBoostTurnHarder() {
        let near = FollowObstacleSteering(side: .left, urgency: 0.9)
        let far = FollowObstacleSteering(side: .left, urgency: 0.3)
        XCTAssertLessThan(near.innerRatio(boost: 0), far.innerRatio(boost: 0))
        XCTAssertLessThan(far.innerRatio(boost: 1), far.innerRatio(boost: 0))
        XCTAssertEqual(near.innerRatio(boost: 1), FollowObstacleSteering.sharpestRatio, accuracy: 1e-9)
    }

    func testFeedbackBoostsWeakTurnAndRelaxesWhenTurning() {
        let steering = FollowObstacleSteering(side: .left, urgency: 0.6)
        var feedback = FollowObstacleTurnFeedback()
        var time = 0.0, yaw = 1.37
        _ = feedback.observe(steering: steering, yaw: yaw, at: time)
        for _ in 0..<4 {
            time += 0.5; yaw -= 0.005
            _ = feedback.observe(steering: steering, yaw: yaw, at: time)
        }
        XCTAssertEqual(feedback.boost, 1, accuracy: 1e-9)
        time += 0.5; yaw -= 0.5
        let away = feedback.observe(steering: steering, yaw: yaw, at: time)
        XCTAssertEqual(away ?? 0, 1, accuracy: 1e-9)
        XCTAssertEqual(feedback.boost, 0.75, accuracy: 1e-9)
        _ = feedback.observe(steering: nil, yaw: yaw, at: time + 0.1)
        XCTAssertEqual(feedback.boost, 0)
    }
}
