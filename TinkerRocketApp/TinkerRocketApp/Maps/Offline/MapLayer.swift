//
//  MapLayer.swift
//  TinkerRocketApp
//
//  Which layer a map shows: the one the user picked last, on any map, or with
//  no connection the saved map of where they are. Every map starts here.
//  Android twin: MapLayer.kt; shared cases:
//  tests_cpp/fixtures/app_behavior/map_layer.json.
//

import Foundation
import CoreLocation
import Combine
import MapKit
import SwiftUI

struct MapOpening: Equatable {
    let source: TileSource
    /// The saved area to center on, while nothing else says where to look.
    var area: OfflineRegion?

    /// - Parameter place: what the map is about, the rocket or the phone; nil
    ///   while neither has a fix.
    static func of(picked: TileSource, online: Bool, place: CLLocationCoordinate2D?,
                   areas: [OfflineRegion]) -> MapOpening {
        guard !online else { return MapOpening(source: picked) }
        let usable = areas.filter { $0.tileSource != nil }.sorted { $0.savedAt > $1.savedAt }
        guard let place else {
            guard let newest = usable.first, let source = newest.tileSource else { return MapOpening(source: picked) }
            return MapOpening(source: source, area: newest)
        }
        let here = usable.filter { $0.spec.covers(place) }.compactMap(\.tileSource)
        // Nothing saved here: another layer would be as empty as this one.
        return MapOpening(source: here.contains(picked) ? picked : here.first ?? picked)
    }
}

extension OfflineRegion {
    /// The whole area, for a map that opens on it.
    var mapRegion: MKCoordinateRegion {
        MKCoordinateRegion(center: center, latitudinalMeters: 2 * radiusMeters, longitudinalMeters: 2 * radiusMeters)
    }
}

/// The layer of one map that is on screen.
@MainActor
final class MapLayer: ObservableObject {
    /// See OfflineTileCache for why the deinit is not isolated.
    nonisolated deinit {}

    static let key = "mapLayer"

    @Published private(set) var source: TileSource
    /// The saved area the map centers on: offline, with no fix to go by.
    @Published private(set) var area: OfflineRegion?

    private let defaults: UserDefaults
    private var picked: TileSource
    private var place: CLLocationCoordinate2D?
    private var online = true
    private var areas: [OfflineRegion] = []
    /// Set by a pick, and once a saved map took over: a weak signal that comes
    /// and goes must not swap the map under the user.
    private var settled = false
    private var watching: Set<AnyCancellable> = []

    /// The connection and the saved areas are the phone's own unless a test
    /// gives others.
    init(defaults: UserDefaults = .standard,
         online: AnyPublisher<Bool, Never>? = nil,
         areas: AnyPublisher<[OfflineRegion], Never>? = nil) {
        self.defaults = defaults
        picked = defaults.string(forKey: Self.key).flatMap(TileSource.init(rawValue:)) ?? .appleHybrid
        source = picked
        (online ?? NetworkMonitor.shared.$isOnline.eraseToAnyPublisher()).sink { [weak self] in self?.online = $0; self?.open() }.store(in: &watching)
        (areas ?? OfflineRegionStore.shared.$regions.eraseToAnyPublisher()).sink { [weak self] in self?.areas = $0; self?.open() }.store(in: &watching)
    }

    /// The user's pick, kept for every map.
    func pick(_ source: TileSource) {
        settled = true
        picked = source
        defaults.set(source.rawValue, forKey: Self.key)
        self.source = source
    }

    var selection: Binding<TileSource> { Binding(get: { self.source }, set: { self.pick($0) }) }

    /// Where the rocket or the phone is.
    func isAbout(_ place: CLLocationCoordinate2D?) {
        guard let place, CLLocationCoordinate2DIsValid(place) else { return }
        self.place = place
        open()
    }

    private func open() {
        guard !settled else { return }
        let opening = MapOpening.of(picked: picked, online: online, place: place, areas: areas)
        // With no fix yet the layer can still change once there is one.
        settled = place != nil && opening.source != picked
        if opening.source != source { source = opening.source }
        if opening.area != area { area = opening.area }
    }
}
