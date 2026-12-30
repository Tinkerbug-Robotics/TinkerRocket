//
//  FrontPage.swift
//  TinkerRocketApp
//
//  The page with no board connected (#2157 `T10-S11`): what most people open
//  the app for first, to find a board and connect, and under it the places that
//  need none, two across.  Android: ScannerScreen.kt.
//

import SwiftUI

struct FrontPageView: View {
    @ObservedObject var fleet: BLEFleet
    let locationManager: LocationManager
    @Binding var activeSheet: DashboardSheet?

    var body: some View {
        OwnerLines(fleet: fleet)
        LeftRocketLines(devices: fleet.knownDevices)
        ScanControls(fleet: fleet)
        DevicePickerView(fleet: fleet)
        FrontPageButtons(fleet: fleet, locationManager: locationManager, activeSheet: $activeSheet)
    }
}

private struct FrontPageButtons: View {
    let fleet: BLEFleet
    let locationManager: LocationManager
    @Binding var activeSheet: DashboardSheet?
    @Environment(\.dynamicTypeSize) private var textSize

    var body: some View {
        // One below the other when the text is too large for two across.
        if textSize.isAccessibilitySize {
            VStack(spacing: 12) {
                rockets
                devices
                flights
                landings
                checklist
                drift
            }
        } else {
            Grid(horizontalSpacing: 12, verticalSpacing: 12) {
                GridRow { rockets; devices }
                GridRow { flights; landings }
                GridRow { checklist; drift }
            }
        }
    }

    /// Every rocket and its settings (docs/plans/rockets-and-devices.md).
    private var rockets: some View {
        NavigationLink(destination: RocketProfileView(device: nil)) {
            FrontPageLabel(title: "Rockets", icon: Image("RocketIcon"), color: .orange)
        }
    }

    /// The boards that have been set up, to rename them and to manage their
    /// network IDs, also while they are off: a change waits for the board.
    private var devices: some View {
        NavigationLink(destination: DeviceManagerView(fleet: fleet)) {
            FrontPageLabel(title: "My Devices", icon: Image(systemName: "list.bullet.rectangle"), color: .indigo)
        }
    }

    private var flights: some View {
        NavigationLink(destination: FlightLogsView()) {
            FrontPageLabel(title: "Saved Flights", icon: Image(systemName: "archivebox.fill"), color: .blue)
        }
    }

    /// The last three flights' landings on a map, with no board and no signal
    /// needed: for a flyer whose app closed before they reached the rocket.
    private var landings: some View {
        NavigationLink(destination: SavedLandingsMapView(landingLog: fleet.landingLog, locationManager: locationManager)) {
            FrontPageLabel(title: "Saved Landings", icon: Image(systemName: "mappin.and.ellipse"),
                           color: TRColor.savedLanding)
        }
    }

    /// The Step Menu and every rocket's checklist: prepared at the table,
    /// finished at the pad from the dashboard.
    private var checklist: some View {
        NavigationLink(destination: PreflightMasterView()) {
            FrontPageLabel(title: "Preflight Checklist", icon: Image(systemName: "checklist"), color: .teal)
        }
    }

    /// Slate, not red: red is for trouble.
    private var drift: some View {
        Button { activeSheet = .driftCast(rocket: nil) } label: {
            FrontPageLabel(title: DriftPredictionView.title, icon: Image(systemName: "wind"), color: TRColor.driftCast)
        }
    }
}

private struct FrontPageLabel: View {
    let title: String
    let icon: Image
    let color: Color
    @Environment(\.dynamicTypeSize) private var textSize
    @ScaledMetric(relativeTo: .callout) private var iconSize: CGFloat = 22

    var body: some View {
        let layout = textSize.isAccessibilitySize
            ? AnyLayout(HStackLayout(spacing: 12)) : AnyLayout(VStackLayout(spacing: 6))
        layout {
            icon.resizable()
                .renderingMode(.template)
                .aspectRatio(contentMode: .fit)
                .frame(width: iconSize, height: iconSize)
                .accessibilityHidden(true)
            Text(title)
                .font(.callout.weight(.medium))
                .multilineTextAlignment(.center)
        }
        .padding(.horizontal, 8)
        .padding(.vertical, 12)
        // As high as the one beside it, also when that one takes two lines.
        .frame(maxWidth: .infinity, maxHeight: .infinity)
        .background(color)
        .foregroundColor(.white)
        .cornerRadius(TRShape.radiusButton)
    }
}
