//
//  FileListPaging.swift
//  TinkerRocketApp
//
//  A board's file list, a page at a time: how many entries to ask for, and
//  what a full page is (#1144, #2210).  Android's FilePageNavigator has the
//  same rules, and tests_cpp/fixtures/app_behavior/file_list_paging.json has
//  the cases both apps are held to.
//

import Foundation

enum FileListPaging {

    /// `{"name":"` 9 + filename ≤ 27 + `","size":` 9 + ≤ 10 digits + `}` 1.
    /// A base station's entry.  The firmware's `kFileListEntryMaxBytes`.
    static let entryMaxBytes = 56

    /// A rocket's entry can end `,"fid":65535` (#2210), 12 bytes more.  The
    /// firmware's `kFileListEntryWithIdMaxBytes`, which the rocket sizes its
    /// own page with: asking with this width is what makes the page it sends
    /// as long as the page asked for.
    static let entryWithFlightIDMaxBytes = 68

    static let maxPerPage = 16

    /// What a board older than #1144 sends whatever it is asked, and what
    /// the app asks for until the link's data size is agreed.
    static let defaultPerPage = 5

    /// Entries that fit one notification: `n*E + (n-1) + 2 <= budget`.
    static func entriesThatFit(_ budgetBytes: Int, entryBytes: Int) -> Int {
        if budgetBytes < entryBytes + 2 { return 1 }
        return (budgetBytes - 1) / (entryBytes + 1)
    }

    /// The page size to ask a board for.  `budgetBytes` is what one
    /// notification carries, the link's data size less 3.
    static func perPage(budgetBytes: Int, baseStation: Bool) -> Int {
        // 20 is the size before any is agreed (ATT MTU 23).  It means "not
        // agreed yet", not "this link carries 20 bytes": guessing low there
        // would make paging crawl for that window, and a link stuck at 23
        // cannot carry one entry anyway.
        if budgetBytes <= 20 { return defaultPerPage }
        let entry = baseStation ? entryMaxBytes : entryWithFlightIDMaxBytes
        return min(max(entriesThatFit(budgetBytes, entryBytes: entry), 1), maxPerPage)
    }

    /// How many entries a full page from this board has: what was asked for,
    /// or the 5 an older board sends whatever is asked, or the largest page
    /// it has sent.  A short last page does not make it smaller.
    ///
    /// It used to start at 5 and only grow, so on a link that carries fewer
    /// than five entries no page ever counted as full: the list stopped at
    /// its first page and the page count was taken in fives.
    static func fullPage(asked: Int, largestServed: Int) -> Int {
        max(min(asked, defaultPerPage), largestServed)
    }

    /// Whether another page follows one with `count` entries.
    static func hasMore(count: Int, fullPage: Int) -> Bool {
        count > 0 && count >= fullPage
    }
}
