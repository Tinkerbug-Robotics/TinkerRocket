//
//  RocketPackageInbox.swift
//  TinkerRocketApp
//
//  A .trfw opened from another app (AirDrop, Mail, Files) waits here until
//  the firmware screen of a connected rocket picks it up
//  (docs/plans/rocket-firmware-bundle.md). Nothing is flashed from here: the
//  rocket update card reads the file again and checks both images against the
//  rocket in front of it, as for a file picked there.
//

import Combine
import Foundation

@MainActor
final class RocketPackageInbox: ObservableObject {

    static let shared = RocketPackageInbox()

    nonisolated deinit {}

    struct Received: Equatable {
        let name: String
        let data: Data
    }

    /// The file waiting for a rocket, if any.
    @Published private(set) var pending: Received?
    /// What to tell the user now that a file arrived, for the app's alert.
    @Published var notice: String?

    /// Take a file another app handed over. The copy in the app's Inbox is
    /// removed once read: the bytes live here until used or replaced.
    func receive(_ url: URL) {
        guard url.isFileURL,
              url.pathExtension.lowercased() == RocketPackage.fileExtension else { return }
        let open = url.startAccessingSecurityScopedResource()
        defer { if open { url.stopAccessingSecurityScopedResource() } }
        guard let data = try? Data(contentsOf: url) else {
            notice = "Could not read \(url.lastPathComponent)."
            return
        }
        if url.path.contains("/Inbox/") { try? FileManager.default.removeItem(at: url) }
        switch RocketPackage.read(data) {
        case .failure(let why):
            pending = nil
            notice = why.message
        case .success(let c):
            pending = Received(name: url.lastPathComponent, data: data)
            notice = "Firmware for a \(Self.productName(c.bundle.product)) "
                + "\(c.bundle.board.uppercased()) (\(c.tag)) is ready. Connect to the rocket "
                + "and tap Update firmware in its Settings to install it."
        }
    }

    /// The waiting file, handed to the firmware screen once.
    func take() -> Received? {
        defer { pending = nil }
        return pending
    }

    static func productName(_ product: String) -> String {
        switch product {
        case "tinker-mantis": return "Tinker-Mantis"
        case "tinker-beetle": return "Tinker-Beetle"
        default: return product
        }
    }
}
