// The Cogu look in one place: white, black and orange (the colours of the final robot), rounded type, a 4-pt
// spacing grid. Colours live in Assets.xcassets with a dark-mode variant each.

import SwiftUI

enum Theme {
    // MARK: colour
    static let orange = Color("CoguOrange")
    static let ink = Color("CoguInk")           // black on white, white on black
    static let canvas = Color("CoguCanvas")     // the screen
    static let surface = Color("CoguSurface")   // cards
    static let hero = Color("CoguHero")         // the black status card, dark in both modes
    static let line = Color("CoguLine")         // hairlines, rings

    // MARK: spacing (4-pt grid)
    static let s1: CGFloat = 4
    static let s2: CGFloat = 8
    static let s3: CGFloat = 12
    static let s4: CGFloat = 16
    static let s5: CGFloat = 20
    static let s6: CGFloat = 24

    // MARK: shape
    static let cardRadius: CGFloat = 22
    static let tileRadius: CGFloat = 18
    static let minTap: CGFloat = 44

    // MARK: motion
    static let snappy = Animation.spring(duration: 0.25, bounce: 0.2)
    static let calm = Animation.easeInOut(duration: 0.35)

    // MARK: numbers, Brazilian style (vírgula decimal), whatever the phone's region
    static let locale = Locale(identifier: "pt_BR")

    static func number(_ x: Double, digits: Int, sign: Bool = false) -> String {
        let style = FloatingPointFormatStyle<Double>(locale: locale)
            .precision(.fractionLength(digits))
            .sign(strategy: sign ? .always(includingZero: false) : .automatic)
        return x.formatted(style)
    }
}

/// Small uppercase section label ("POSTURA", "DIREÇÃO").
struct SectionLabel: View {
    let text: String
    var body: some View {
        Text(text.uppercased())
            .font(.caption.weight(.semibold))
            .tracking(1.4)
            .foregroundStyle(.secondary)
            .accessibilityAddTraits(.isHeader)
    }
}
