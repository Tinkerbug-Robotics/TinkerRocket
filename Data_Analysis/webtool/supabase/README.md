# TinkerRocket accounts: setting up the server

The web tool keeps flyers' flights in a Supabase project: sign-in by an
emailed code, a `flights` table, and a private `flights` file bucket. The
page talks to it from the browser (`../cloud.js`). What anyone may read or
write is enforced here, in the database, by the migration in `migrations/`.

Until `../cloud-config.js` names a project, the page has no accounts and
works as before.

## One-time setup

1. **Create the project** at https://supabase.com (an organization, then a
   project; pick a US region). Under *Data access*: keep *Enable Data API*
   on (the page uses it), leave *Grant API access to new tables
   automatically* off (the migration grants exactly what it needs), and turn
   *Enable RLS on new tables automatically* on as a safety net. Keep the
   database password in a password manager; only the CLI needs it. The Free plan is enough to try it. Before real
   users, move to Pro: Free pauses a project after a week without use, caps
   one file at 50 MB, and has 1 GB of file storage.
2. **Run the migration.** Dashboard, SQL Editor, New query: paste
   `migrations/20261130000000_flight_accounts.sql` and run it. (With the
   Supabase CLI, `supabase link` and `supabase db push` from
   `Data_Analysis/webtool` do the same.)
3. **File size.** Project Settings, Storage: set the upload limit to at
   least 200 MB (the bucket's own limit). The longest log so far is 76 MB.
4. **Sign-in by code.** Authentication, Sign In / Providers, Email: keep it
   on. Authentication, Emails, the *Magic Link* template: the page asks for a
   code, so the email must show `{{ .Token }}`. For example:

   ```
   <h2>Your TinkerRocket sign-in code</h2>
   <p>{{ .Token }}</p>
   <p>It works once and expires in an hour. If you did not ask for it, ignore this email.</p>
   ```

   Change *Confirm signup* the same way: depending on the project's
   settings, a new address's first sign-in can use that template instead.
5. **Outgoing email.** Supabase's own mail service sends only to the
   project's team members, at a few emails an hour. For anyone else,
   Authentication, Emails, SMTP Settings: use your own SMTP server. The
   tinkerbugrobotics.com mail is Namecheap Private Email
   (`mail.privateemail.com`, port 465, SSL), for example from a
   `noreply@` mailbox. Use an **app password** (webmail Settings, Launch
   Security Center, App passwords), not the mailbox password: on 11-30 the
   mailbox password worked in webmail and was refused for SMTP with
   `535 password_mismatch`. The templates can be edited only once custom
   SMTP is saved. Authentication, Logs shows the SMTP error when an email
   fails.
6. **Site URL.** Authentication, URL Configuration: set Site URL to where the
   tool is served: `https://flights.tinkerbugrobotics.com/`.
   Codes do not use it, but Supabase puts it in its emails.
7. **Point the page at it.** Project Settings, API: copy the Project URL and
   the publishable key (or the legacy `anon` key) into `../cloud-config.js`.
   Both are public by design; never put the `service_role` or secret key in
   the page.

## What the database enforces

- A flyer reads and writes only their own rows and files
  (`flights/<user id>/<flight id>/…`).
- Anyone can read a public flight's row and its report. Its log files are
  readable only when the owner shares them (`share_data`).
- A flight can be made public only after its owner picks a handle.
- Each flyer's files are capped at `storage_quota()` (5 GiB; change it in the
  migration).
- `delete_my_account()` removes the account, its profile and every row; the
  page deletes the files first.

## Trying it without a project

`../dev/mock_supabase.py` answers the same calls from memory, with the same
rules written again in Python, and a seeded flyer `@alice`. See its
docstring. It checks the page, not this SQL: the SQL has to run on a real
project (or a local `supabase start`, which needs Docker) to be tested.
