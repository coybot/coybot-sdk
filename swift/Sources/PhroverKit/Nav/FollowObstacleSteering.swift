import Foundation
import RoverNav

struct DepthFlankPoint: Equatable, Sendable {
    let side: DepthObstacleSide
    let gap: Double
    let forward: Double
}

struct FollowObstacleSteering: Equatable, Sendable {
    let side: DepthObstacleSide
    let urgency: Double

    static let horizon = 1.2
    static let nearForward = 0.35
    static let lateralReach = 0.45
    static let activation = 0.1
    static let gentlestRatio = 0.65
    static let sharpestRatio = 0.15
    static let maximumWheelSpeed = 0.12
    static let retention = 0.3

    static func assess(_ points: [DepthFlankPoint]) -> Self? {
        var left = 0.0, right = 0.0
        for point in points where point.forward.isFinite && point.gap.isFinite &&
            point.forward >= 0.2 && point.forward <= horizon {
            let ahead = min(1, max(0, (horizon - point.forward) / (horizon - nearForward)))
            let beside = min(1, max(0, (lateralReach - max(0, point.gap)) / lateralReach))
            let urgency = (ahead * beside).squareRoot()
            switch point.side {
            case .left: left = max(left, urgency)
            case .right: right = max(right, urgency)
            case .front, .both: continue
            }
        }
        let dominant = max(left, right), other = min(left, right)
        guard dominant >= activation, other < dominant / 2 else { return nil }
        return .init(side: left > right ? .left : .right, urgency: dominant)
    }

    func innerRatio(boost: Double) -> Double {
        let effective = min(1, urgency + 0.5 * min(1, max(0, boost)))
        return Self.gentlestRatio - (Self.gentlestRatio - Self.sharpestRatio) * effective
    }

    func escape(peak: Double, boost: Double) -> WheelCommand {
        let outer = min(Self.maximumWheelSpeed, peak)
        let inner = outer * innerRatio(boost: boost)
        return side == .left ? .init(left: outer, right: inner) : .init(left: inner, right: outer)
    }

    func enforce(_ command: WheelCommand, boost: Double) -> WheelCommand {
        guard command.left > 0, command.right > 0 else { return command }
        let escape = escape(peak: max(command.left, command.right), boost: boost)
        let outer = side == .left ? escape.left : escape.right
        let requested = side == .left ? command.right / command.left : command.left / command.right
        let inner = outer * max(Self.sharpestRatio, min(innerRatio(boost: boost), requested))
        return side == .left ? .init(left: outer, right: inner) : .init(left: inner, right: outer)
    }

    func awayYawRate(_ yawRate: Double) -> Double { side == .left ? -yawRate : yawRate }

    var expectedAwayYawRate: Double { 0.4 * urgency }
}

struct FollowObstacleTurnFeedback: Sendable {
    private(set) var boost = 0.0
    private var sample: (time: Double, yaw: Double)?
    static let window = 0.4

    mutating func observe(steering: FollowObstacleSteering?, yaw: Double, at time: Double) -> Double? {
        guard let steering, yaw.isFinite, time.isFinite else {
            sample = nil; boost = 0; return nil
        }
        guard let previous = sample else { sample = (time, yaw); return nil }
        let elapsed = time - previous.time
        guard elapsed >= Self.window else { return nil }
        let delta = atan2(sin(yaw - previous.yaw), cos(yaw - previous.yaw))
        let away = steering.awayYawRate(delta / elapsed)
        if away < steering.expectedAwayYawRate / 2 {
            boost = min(1, boost + 0.25)
        } else if away > steering.expectedAwayYawRate {
            boost = max(0, boost - 0.25)
        }
        sample = (time, yaw)
        return away
    }
}
