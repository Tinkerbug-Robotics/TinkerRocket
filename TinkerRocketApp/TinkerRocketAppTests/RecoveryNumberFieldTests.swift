//
//  RecoveryNumberFieldTests.swift
//  TinkerRocketAppTests
//
//  The rocket page's Recovery numbers (Apogee, Drogue Rate, Main Deploy,
//  Main Rate) keep their own text while edited and save when the field is
//  left. Before, every keystroke saved: deleting a Main Deploy of "700" saved
//  70, then 7, and the emptied field showed "7" again before the new number
//  could be typed (user report, 2026-12-05). And the Drogue switch, which
//  leaves a rocket with one chute its one rate (user, 2026-12-27).
//

import Combine
import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class RecoveryNumberFieldTests: XCTestCase {

    private var window: UIWindow?

    override func tearDown() async throws {
        window?.isHidden = true
        window = nil
    }

    // MARK: - What an entry saves

    func testAnEmptyEntrySavesNothing() {
        XCTAssertNil(RecoveryNumberField.valueToSave("", min: 1))
        XCTAssertNil(RecoveryNumberField.valueToSave("  ", min: 1))
    }

    func testAnEntryThatIsNotANumberSavesNothing() {
        XCTAssertNil(RecoveryNumberField.valueToSave(".", min: 1))
        XCTAssertNil(RecoveryNumberField.valueToSave("abc", min: 1))
    }

    func testAnEntryBelowTheMinimumSavesNothing() {
        XCTAssertNil(RecoveryNumberField.valueToSave("0", min: 1))
        XCTAssertNil(RecoveryNumberField.valueToSave("0.05", min: 0.1))
    }

    func testANumberSavesItself() {
        XCTAssertEqual(RecoveryNumberField.valueToSave("300", min: 1), 300)
        XCTAssertEqual(RecoveryNumberField.valueToSave("1", min: 1), 1)
    }

    func testWhatTheFieldShowsReadsBackAsTheSameNumber() {
        for v in [2950.0, 800, 213.4, 12, 0.1] {
            XCTAssertEqual(RecoveryNumberField.valueToSave(RecoveryNumberField.format(v), min: 0.1), v,
                           "\(v) shown as \(RecoveryNumberField.format(v))")
        }
    }

    /// On the Airframe page 0 is a number that is not entered yet.
    func testAFieldWhereZeroIsNotEnteredYet() {
        XCTAssertEqual(RecoveryNumberField.format(0, emptyIsZero: true), "")
        XCTAssertEqual(RecoveryNumberField.format(0.521, emptyIsZero: true), RecoveryNumberField.format(0.521))
        XCTAssertEqual(RecoveryNumberField.format(0), "0")
        let entries: [(String, Double?)] = [("", 0), ("  ", 0), ("0", 0), ("80", 80), ("-3", nil), ("abc", nil), (".", nil)]
        for (entry, saved) in entries {
            XCTAssertEqual(RecoveryNumberField.valueToSave(entry, min: 0, emptyIsZero: true), saved, "\"\(entry)\"")
        }
    }

    // MARK: - The field on screen

    func testDeletingEveryDigitSavesNothingAndLeavesTheFieldEmpty() async throws {
        let box = RocketBox()
        let field = try await mainDeployField(box)
        XCTAssertEqual(field.text, "700")

        field.becomeFirstResponder()
        await settle(0.3)
        field.selectedTextRange = field.textRange(from: field.endOfDocument, to: field.endOfDocument)
        for _ in 0..<3 {
            field.deleteBackward()
            await settle(0.3)
        }
        XCTAssertEqual(field.text, "", "the emptied field shows nothing, not a saved digit")
        XCTAssertEqual(box.rocket.mainDeployAltAglFt, 700)
        XCTAssertEqual(box.saves, 0, "nothing saved while typing")

        field.insertText("300")
        await settle(0.3)
        XCTAssertEqual(field.text, "300")
        XCTAssertEqual(box.saves, 0, "still nothing saved until the field is left")

        field.resignFirstResponder()
        await settle(0.3)
        XCTAssertEqual(box.rocket.mainDeployAltAglFt, 300)
        XCTAssertEqual(box.saves, 1)
        XCTAssertEqual(field.text, "300")
    }

    func testLeavingTheFieldEmptyKeepsTheSavedNumber() async throws {
        let box = RocketBox()
        let field = try await mainDeployField(box)

        field.becomeFirstResponder()
        await settle(0.3)
        field.selectedTextRange = field.textRange(from: field.beginningOfDocument, to: field.endOfDocument)
        field.deleteBackward()
        await settle(0.3)
        field.resignFirstResponder()
        await settle(0.3)

        XCTAssertEqual(box.rocket.mainDeployAltAglFt, 700)
        XCTAssertEqual(box.saves, 0)
        XCTAssertEqual(field.text, "700", "the field shows the saved number again")
    }

    func testANumberBelowTheMinimumIsNotSaved() async throws {
        let box = RocketBox()
        let field = try await mainDeployField(box)

        field.becomeFirstResponder()
        await settle(0.3)
        field.selectedTextRange = field.textRange(from: field.beginningOfDocument, to: field.endOfDocument)
        field.insertText("0")
        await settle(0.3)
        field.resignFirstResponder()
        await settle(0.3)

        XCTAssertEqual(box.rocket.mainDeployAltAglFt, 700)
        XCTAssertEqual(box.saves, 0)
        XCTAssertEqual(field.text, "700")
    }

    func testFocusingAndLeavingWithoutTypingSavesNothing() async throws {
        let box = RocketBox()
        let field = try await mainDeployField(box)

        field.becomeFirstResponder()
        await settle(0.3)
        field.resignFirstResponder()
        await settle(0.3)

        XCTAssertEqual(box.saves, 0)
    }

    func testAChangeMadeElsewhereShowsInTheField() async throws {
        let box = RocketBox()
        let field = try await mainDeployField(box)

        box.rocket.mainDeployAltAglFt = 450
        await settle(0.3)

        XCTAssertEqual(field.text, "450")
    }

    // MARK: - The Drogue switch

    /// Off, the rocket has one rate: Apogee and Descent Rate are left, and the
    /// two numbers that went are kept.
    func testTheDrogueSwitchLeavesApogeeAndTheOneRate() async throws {
        let box = RocketBox()
        let root = await host(Harness(box: box))
        let toggle = try XCTUnwrap(views(UISwitch.self, in: root.view).first, "the Drogue switch")
        XCTAssertTrue(toggle.isOn, "a rocket has a drogue until it is switched off")
        XCTAssertEqual(placeholders(in: root), ["Apogee", "Drogue Rate", "Main Deploy", "Main Rate"])

        toggle.setOn(false, animated: false)
        toggle.sendActions(for: .valueChanged)
        await settle(0.5)

        XCTAssertFalse(box.rocket.hasDrogue)
        XCTAssertEqual(placeholders(in: root), ["Apogee", "Descent Rate"])
        XCTAssertEqual(box.rocket.drogueRateFps, 60)
        XCTAssertEqual(box.rocket.mainDeployAltAglFt, 700)

        box.rocket.hasDrogue = true
        await settle(0.5)
        XCTAssertEqual(placeholders(in: root), ["Apogee", "Drogue Rate", "Main Deploy", "Main Rate"])
    }

    func testTheOneRateIsCalledTheDescentRate() {
        XCTAssertEqual(RecoveryFields.mainRateLabel(hasDrogue: true), "Main Rate")
        XCTAssertEqual(RecoveryFields.mainRateLabel(hasDrogue: false), "Descent Rate")
    }

    // MARK: - Helpers

    /// The fields' names, from the top.
    private func placeholders(in root: UIViewController) -> [String] {
        views(UITextField.self, in: root.view)
            .sorted { $0.convert($0.bounds, to: nil).minY < $1.convert($1.bounds, to: nil).minY }
            .map { $0.placeholder ?? "" }
    }

    /// The rocket the fields edit, and how many times they saved to it.
    private final class RocketBox: ObservableObject {
        @Published var rocket = Rocket(name: "Atlas")
        var saves = 0
    }

    private struct Harness: View {
        @ObservedObject var box: RocketBox
        var body: some View {
            Form {
                RecoveryFields(rocket: box.rocket) { mutate in
                    mutate(&box.rocket)
                    box.saves += 1
                }
            }
        }
    }

    /// Shows the four fields and returns Main Deploy's (the third from the top).
    private func mainDeployField(_ box: RocketBox) async throws -> UITextField {
        let root = await host(Harness(box: box))
        let fields = views(UITextField.self, in: root.view)
            .sorted { $0.convert($0.bounds, to: nil).minY < $1.convert($1.bounds, to: nil).minY }
        XCTAssertEqual(fields.count, 4, "Apogee, Drogue Rate, Main Deploy, Main Rate")
        return try XCTUnwrap(fields.count == 4 ? fields[2] : nil)
    }

    private func host<V: View>(_ view: V) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 844)
        let controller = UIHostingController(rootView: view)
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle(0.5)
        return controller
    }

    /// A list keeps the rows it took off the screen, hidden: they are left out.
    private func views<T: UIView>(_ type: T.Type, in view: UIView) -> [T] {
        if view.isHidden { return [] }
        return ((view as? T).map { [$0] } ?? []) + view.subviews.flatMap { views(type, in: $0) }
    }
}
