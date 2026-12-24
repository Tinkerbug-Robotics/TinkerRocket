//
//  AccessibilityAutomation.swift
//  TinkerRocketAppTests
//

import UIKit

/// The simulator's accessibility automation setting, from libAccessibility
/// (private API, the AccessibilitySnapshot library's way in). Hosted
/// tests turn it on to find and activate SwiftUI Buttons: SwiftUI builds
/// their accessibility elements only for an accessibility client. `get` is
/// nil where the library or its symbols are missing. While it is on, UIKit's
/// animations are off: the tests don't wait for them.
enum AccessibilityAutomation {
    private typealias Getter = @convention(c) () -> Int32
    private typealias Setter = @convention(c) (Int32) -> Void
    private static let library = dlopen("/usr/lib/libAccessibility.dylib", RTLD_NOW)

    static func get() -> Int32? {
        guard let symbol = dlsym(library, "_AXSAutomationEnabled") else { return nil }
        return unsafeBitCast(symbol, to: Getter.self)()
    }

    @MainActor static func set(_ on: Int32) {
        UIView.setAnimationsEnabled(on == 0)
        guard let symbol = dlsym(library, "_AXSSetAutomationEnabled") else { return }
        unsafeBitCast(symbol, to: Setter.self)(on)
    }
}
