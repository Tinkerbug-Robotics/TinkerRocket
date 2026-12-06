/* Where TinkerRocket accounts live: the Supabase project's URL and its
   publishable (anon) key, from the dashboard's Project Settings → API.

   Both are public by design. The key only identifies the project; what any
   request may read or write is decided by the database's own rules
   (supabase/migrations/), never by this page. Left empty, the page has no
   accounts: flights stay in this browser and Public logs is empty.

   A classic script, not a module, so the service worker can load it too
   (importScripts in sw.js). */
self.TR_CLOUD = {
  url: "https://uwaqcnhdpdodysuucuzi.supabase.co",
  key: "sb_publishable_HjQmCisC36MNPQWWpSd-zg_y9pQcNSD",
};
