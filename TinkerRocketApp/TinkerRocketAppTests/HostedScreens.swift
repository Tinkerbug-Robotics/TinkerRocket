//
//  HostedScreens.swift
//  TinkerRocketAppTests
//
//  Reading and working a hosted SwiftUI screen the way VoiceOver does: a test
//  can't tap a SwiftUI button, it activates the button's accessibility element.
//  SwiftUI builds those only for an accessibility client, so a test class that
//  uses them turns AccessibilityAutomation on.
//

import UIKit
import XCTest
@testable import TinkerRocketApp

/// Gives the screen the time to show what a test just did. That takes the main
/// thread a few turns. When the machine stalls, one long sleep is over after a
/// single turn, and the test reads a screen that is not drawn yet. So this
/// sleeps in short steps: a stall, however long, costs one of them. The CI
/// runner does stall, for seconds.
@MainActor
func settle(_ seconds: TimeInterval = 0.25) async {
    let steps = max(1, (seconds / 0.025).rounded(.up))
    for _ in 0..<Int(steps) {
        try? await Task.sleep(nanoseconds: UInt64(seconds / steps * 1_000_000_000))
    }
}

@MainActor
extension UIViewController {
    /// What the screen says. Not what is presented over it.
    var labels: Set<String> { Set(Self.elements(in: view!).compactMap(\.accessibilityLabel)) }

    /// What each element reads out after its label, by that label.
    var values: [String: String] {
        Dictionary(Self.elements(in: view!).compactMap { element in
            element.accessibilityLabel.flatMap { label in element.accessibilityValue.map { (label, $0) } }
        }, uniquingKeysWith: { first, _ in first })
    }

    /// What on it can be tapped.
    var buttons: Set<String> {
        Set(Self.elements(in: view!).filter { $0.accessibilityTraits.contains(.button) }.compactMap(\.accessibilityLabel))
    }

    /// The button or row with this label, with `last` the lowest one on the
    /// screen. A row's starts with its name: "Atlas, No boards".
    func element(_ label: String, last: Bool = false) throws -> NSObject {
        let all = Self.elements(in: view!).filter {
            let has = $0.accessibilityLabel ?? ""
            return has == label || has.hasPrefix(label + ",")
        }
        return try XCTUnwrap(last ? all.max { $0.accessibilityFrame.minY < $1.accessibilityFrame.minY } : all.first,
                             "no \(label) in \(labels)")
    }

    /// A disabled one takes no tap.
    func tap(_ label: String, last: Bool = false, disabled: Bool = false) async throws {
        let element = try element(label, last: last)
        XCTAssertEqual(element.accessibilityTraits.contains(.notEnabled), disabled, label)
        let taken = element.accessibilityActivate()
        if !disabled { XCTAssertTrue(taken, "\(label) takes no tap") }
        await settle()
    }

    /// Leaves a page for the one before it. The Back button takes no tap here.
    func goBack() async throws {
        let left = try XCTUnwrap(navigation, "no pages").popViewController(animated: false)
        XCTAssertNotNil(left, "no page before this one")
        await settle()
    }

    private var navigation: UINavigationController? {
        self as? UINavigationController ?? children.lazy.compactMap(\.navigation).first
    }

    /// The alert over the screen, once it is up.
    func alert() async throws -> UIAlertController {
        for _ in 0..<30 where alertNow == nil { await settle(0.1) }
        return try XCTUnwrap(alertNow, "no alert")
    }

    /// After the time one would take to come up, or to go.
    func hasAlert() async -> Bool {
        await settle(0.5)
        return alertNow != nil
    }

    private var alertNow: UIAlertController? { topSheet as? UIAlertController }

    /// Opens a pyro channel's page from its row in Settings, and waits until it
    /// is up and filled.
    func openChannel(_ channel: Int) async throws -> UIViewController {
        try await tap(PyroChannelText.title(channel))
        for _ in 0..<60 {
            if let page = topSheet, !page.isBeingPresented, page.labels.contains("Enabled") { return page }
            await settle(0.1)
        }
        return try XCTUnwrap(nil, "no page: \(topSheet?.labels ?? [])")
    }

    /// What is presented over the screen, the last one.
    var topSheet: UIViewController? {
        var top = presentedViewController
        while let next = top?.presentedViewController { top = next }
        return top
    }

    func waitForNoSheet(line: UInt = #line) async {
        for _ in 0..<60 where presentedViewController != nil { await settle(0.1) }
        XCTAssertNil(presentedViewController, "\(topSheet?.labels ?? [])", line: line)
        await settle()
    }

    /// The items of the screen's one menu, in order, and which are checked.
    func menuItems() async throws -> (titles: [String], checked: [String]) {
        let (_, items) = try await openMenu(0)
        return (items.map(\.title), items.filter { $0.state == .on }.map(\.title))
    }

    /// Picks an item of that menu; on a screen with more of them, of the one at `menu`.
    func pick(_ title: String, menu: Int = 0) async throws {
        let (button, items) = try await openMenu(menu)
        let item = try XCTUnwrap(items.first { $0.title == title }, "no \(title) in \(items.map(\.title))")
        item.performWithSender(nil, target: nil)
        button.contextMenuInteraction?.dismissMenu()
        await settle(0.5)
    }

    /// SwiftUI fills a menu when it opens.
    private func openMenu(_ index: Int) async throws -> (UIButton, [UIAction]) {
        guard #available(iOS 17.4, *) else { throw XCTSkip("a test can't open a menu before iOS 17.4") }
        // From the top: a list keeps its rows in any order.
        let button = try XCTUnwrap(Self.views(UIButton.self, in: view!).filter { $0.menu != nil }
            .sorted { $0.convert($0.bounds, to: nil).minY < $1.convert($1.bounds, to: nil).minY }
            .dropFirst(index).first, "no menu")
        button.performPrimaryAction()
        await settle()
        return (button, button.menu.map(Self.actions) ?? [])
    }

    /// Picks an item of the menu that a long press on a list's row opens. The
    /// list makes it when it is asked for one, and keeps that to itself; this
    /// asks as UIKit does.
    func pick(_ title: String, inTheMenuOf row: String) async throws {
        let (list, path, point) = try place(of: row)
        let configuration = try XCTUnwrap(
            list.delegate?.collectionView?(list, contextMenuConfigurationForItemsAt: [path], point: point), "no menu")
        typealias Provider = @convention(block) ([UIMenuElement]) -> UIMenu?
        let block = try XCTUnwrap(configuration.value(forKey: "actionProvider") as AnyObject?, "no menu")
        let items = unsafeBitCast(block, to: Provider.self)([]).map(Self.actions) ?? []
        try XCTUnwrap(items.first { $0.title == title }, "no \(title) in \(items.map(\.title))")
            .performWithSender(nil, target: nil)
        await settle()
    }

    /// Taps a button that a swipe to the left on a list's row brings up. The
    /// list's layout has them; this asks it as UIKit does.
    func pick(_ title: String, bySwiping row: String) async throws {
        let (list, path, _) = try place(of: row)
        let ask = Selector(("_trailingSwipeActionsConfigurationForIndexPath:")), layout = list.collectionViewLayout
        let answer = layout.responds(to: ask) ? layout.perform(ask, with: path)?.takeUnretainedValue() : nil
        let buttons = (answer as? UISwipeActionsConfiguration)?.actions ?? []
        let button = try XCTUnwrap(buttons.first { $0.title == title }, "no \(title) in \(buttons.map(\.title))")
        button.handler(button, list) { _ in }
        await settle()
    }

    /// Where a row is in the screen's list.
    private func place(of row: String) throws -> (UICollectionView, IndexPath, CGPoint) {
        let list = try XCTUnwrap(Self.views(UICollectionView.self, in: view!).first, "no list")
        let frame = list.convert(try element(row).accessibilityFrame, from: nil)
        let point = CGPoint(x: frame.midX, y: frame.midY)
        return (list, try XCTUnwrap(list.indexPathForItem(at: point), "\(row) is not on the screen"), point)
    }

    private static func actions(_ element: UIMenuElement) -> [UIAction] {
        (element as? UIMenu)?.children.flatMap(actions) ?? [element].compactMap { $0 as? UIAction }
    }

    /// The pages of a rocket's settings that Settings has a row for now, one
    /// that can be opened.
    var groups: [RocketSettingsGroup] {
        let rows = Self.elements(in: view!).filter {
            $0.accessibilityTraits.contains(.button) && !$0.accessibilityTraits.contains(.notEnabled)
        }.compactMap(\.accessibilityLabel)
        return RocketSettingsGroup.allCases.filter { group in
            rows.contains { $0 == group.title || $0.hasPrefix(group.title + ",") }
        }
    }

    /// Opens one of them, from Settings or from another one, once its row is
    /// there: a new screen may take a moment.
    func open(_ group: RocketSettingsGroup) async throws {
        if let pages = navigation?.viewControllers.count, pages > 1 { try await goBack() }
        for _ in 0..<30 where !groups.contains(group) { await settle(0.1) }
        XCTAssertTrue(groups.contains(group), "no \(group) in \(groups)")
        try await tap(group.title)
        // The page moves in, and Settings goes.
        for _ in 0..<60 where !groups.isEmpty || navigation?.transitionCoordinator != nil { await settle(0.05) }
        XCTAssertEqual(groups, [], "\(group) did not open")
    }

    /// What the text fields hold.
    var fields: [String] { Self.views(UITextField.self, in: view!).map { $0.text ?? "" } }

    /// What those hold that can be typed in.
    var openFields: [String] { Self.views(UITextField.self, in: view!).filter(\.isEnabled).map { $0.text ?? "" } }

    /// What the one that is typed in holds.
    var focusedField: String? {
        Self.views(UITextField.self, in: view!).first(where: \.isFirstResponder)?.text
            ?? Self.views(UITextView.self, in: view!).first(where: \.isFirstResponder)?.text
    }

    /// Types over what the field that shows `text` holds, and leaves it. One
    /// with more than one line is a text view.
    func type(_ new: String, over text: String, leave: Bool = true) async throws {
        let line: (UIView & UITextInput)? = Self.views(UITextField.self, in: view!).first { $0.text == text }
        let lines: (UIView & UITextInput)? = Self.views(UITextView.self, in: view!).first { $0.text == text }
        let field = try XCTUnwrap(line ?? lines, "no \(text) in \(fields)")
        field.becomeFirstResponder()
        await settle(0.15)
        field.selectedTextRange = field.textRange(from: field.beginningOfDocument, to: field.endOfDocument)
        field.insertText(new)
        await settle(0.15)
        guard leave else { return }
        field.resignFirstResponder()
        await settle(0.15)
    }

    /// Presses Return in the field that is typed in.
    func submit() async throws {
        let field = try XCTUnwrap(Self.views(UITextField.self, in: view!).first(where: \.isFirstResponder), "no field")
        XCTAssertEqual(field.delegate?.textFieldShouldReturn?(field), true)
        field.sendActions(for: .editingDidEndOnExit)
        await settle(0.15)
    }

    /// Turns the switch in the row with this label.
    func turn(_ label: String, on: Bool) async throws {
        let toggle = try element(label)
        XCTAssertEqual(toggle.accessibilityValue, on ? "0" : "1", label)
        try await tap(label)
    }

    // A list keeps the rows it took off the screen, hidden: they are left out.

    private static func elements(in element: Any) -> [NSObject] {
        guard let o = element as? NSObject, (o as? UIView)?.isHidden != true else { return [] }
        let children = (o.accessibilityElements ?? []) + ((o as? UIView)?.subviews ?? [])
        return (o.isAccessibilityElement ? [o] : []) + children.flatMap(elements)
    }

    private static func views<T: UIView>(_ type: T.Type, in view: UIView) -> [T] {
        if view.isHidden { return [] }
        return ((view as? T).map { [$0] } ?? []) + view.subviews.flatMap { views(type, in: $0) }
    }
}

@MainActor
extension UIAlertController {
    /// Runs a button's action as a tap does. UIAlertAction keeps its handler
    /// private; this reads it the way UI test helpers commonly do.
    func press(_ title: String) async throws {
        let action = try XCTUnwrap(actions.first { $0.title == title },
                                   "no \(title) in \(actions.compactMap(\.title))")
        XCTAssertTrue(action.isEnabled, title)
        typealias Handler = @convention(block) (UIAlertAction) -> Void
        let block = try XCTUnwrap(action.value(forKey: "handler") as AnyObject?, "\(title) has no handler")
        let handler = unsafeBitCast(block, to: Handler.self)
        dismiss(animated: false)
        handler(action)
        await settle()
    }
}
