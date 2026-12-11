-- TinkerRocket accounts: flights kept on our own Supabase project instead of
-- in each flyer's GitHub repository.
--
-- Run once on a new project: paste into the dashboard's SQL editor, or
-- `supabase db push` from Data_Analysis/webtool after `supabase link`.
-- Setup notes are in ../README.md.
--
-- What the database enforces, so that the page never has to be trusted:
--   · a flyer reads and writes only their own flights and files;
--   · anyone may read a flight its owner made public, and its report;
--   · a public flight's log files are readable only if the owner shared them;
--   · making a flight public needs a public name (a handle) first;
--   · each flyer's files are capped (storage_quota below).
--
-- Layout of the files bucket, one folder per flyer:
--   flights/<user id>/<flight id>/report.html
--   flights/<user id>/<flight id>/data/<file name>

-- Every grant below is made explicitly, so the migration does not depend on
-- the project's "Grant API access to new tables automatically" setting (it
-- is meant to be off).
grant usage on schema public to anon, authenticated;

-- ---------- profiles ----------

-- One row per account, made by the trigger below when the account is. The
-- handle is the flyer's public name (#/pilots/@<handle>); null until chosen.
create table public.profiles (
  id uuid primary key references auth.users (id) on delete cascade,
  handle text unique check (handle ~ '^[a-z0-9][a-z0-9-]{1,29}$'),
  created_at timestamptz not null default now()
);

alter table public.profiles enable row level security;

-- A handle is public by nature. An account without one is not listed.
create policy "profiles: handles are public, your own row always"
  on public.profiles for select
  using (handle is not null or id = (select auth.uid()));

create policy "profiles: change your own"
  on public.profiles for update to authenticated
  using (id = (select auth.uid()))
  with check (id = (select auth.uid()));

revoke all on public.profiles from anon, authenticated;
grant select on public.profiles to anon, authenticated;
grant update (handle) on public.profiles to authenticated;

create function public.handle_new_user() returns trigger
  language plpgsql security definer set search_path = ''
as $$
begin
  insert into public.profiles (id) values (new.id);
  return new;
end;
$$;

create trigger on_auth_user_created
  after insert on auth.users
  for each row execute function public.handle_new_user();

create function public.has_handle() returns boolean
  language sql stable set search_path = ''
as $$
  select exists (
    select 1 from public.profiles
    where id = (select auth.uid()) and handle is not null);
$$;

-- ---------- flights ----------

-- `entry` is the flight-log entry exactly as flightlog.js builds it (the
-- same JSON a GitHub log's flightlog.json holds per flight). The columns
-- beside it are the ones the database itself must read: who owns it, whether
-- it is public, and when it flew, for sorting.
create table public.flights (
  owner uuid not null default auth.uid() references public.profiles (id) on delete cascade,
  id text not null check (id ~ '^[a-z0-9][a-z0-9-]{0,80}$'),
  entry jsonb not null check (
    jsonb_typeof(entry) = 'object'
    and entry ->> 'id' = id
    and octet_length(entry::text) < 65536),
  is_public boolean not null default false,
  -- Whether the public may download the flight's log files. The report of a
  -- public flight is always readable; the files only with this on.
  share_data boolean not null default false,
  flown_at timestamptz,
  created_at timestamptz not null default now(),
  updated_at timestamptz not null default now(),
  primary key (owner, id)
);

create index flights_public_by_date on public.flights (flown_at desc nulls last) where is_public;

alter table public.flights enable row level security;

create policy "flights: public ones, and your own"
  on public.flights for select
  using (is_public or owner = (select auth.uid()));

create policy "flights: add your own"
  on public.flights for insert to authenticated
  with check (owner = (select auth.uid()) and (not is_public or public.has_handle()));

create policy "flights: change your own"
  on public.flights for update to authenticated
  using (owner = (select auth.uid()))
  with check (owner = (select auth.uid()) and (not is_public or public.has_handle()));

create policy "flights: delete your own"
  on public.flights for delete to authenticated
  using (owner = (select auth.uid()));

revoke all on public.flights from anon, authenticated;
grant select on public.flights to anon, authenticated;
grant insert, update, delete on public.flights to authenticated;

create function public.touch_updated_at() returns trigger
  language plpgsql set search_path = ''
as $$
begin
  new.updated_at := now();
  return new;
end;
$$;

create trigger flights_touch
  before update on public.flights
  for each row execute function public.touch_updated_at();

-- Public logs: every flyer with at least one public flight. security_invoker,
-- so the policies above decide which rows it counts: only public ones.
create view public.public_flyers with (security_invoker = true) as
  select p.handle,
         count(*)::int as flights,
         max(f.flown_at) as last_flown,
         max(f.updated_at) as updated
  from public.profiles p
  join public.flights f on f.owner = p.id
  where f.is_public and p.handle is not null
  group by p.handle;

revoke all on public.public_flyers from anon, authenticated;
grant select on public.public_flyers to anon, authenticated;

-- ---------- files ----------

-- Private bucket: every read goes through the policies below. 200 MB a file
-- covers the longest logs so far (76 MB); the project's own upload limit
-- (Storage settings) must be at least this, and the Free plan caps it at 50 MB.
insert into storage.buckets (id, name, public, file_size_limit, allowed_mime_types)
values ('flights', 'flights', false, 209715200,
        array['text/html', 'application/octet-stream', 'application/json', 'text/csv', 'text/plain'])
on conflict (id) do nothing;

-- Per-flyer cap. At about 25 MB a flight (the sample flight: a 19 MB report
-- and 5.5 MB of log files), 5 GiB is roughly 200 flights. Change the number
-- here to change the cap.
create function public.storage_quota() returns bigint
  language sql immutable
as $$ select 5::bigint * 1024 * 1024 * 1024 $$;

-- Bytes the signed-in flyer's files take. Security definer so it can sum the
-- metadata without a select policy in the way; it only ever counts the
-- caller's own folder.
create function public.storage_used() returns bigint
  language sql stable security definer set search_path = ''
as $$
  select coalesce(sum((o.metadata ->> 'size')::bigint), 0)
  from storage.objects o
  where o.bucket_id = 'flights'
    and (storage.foldername(o.name))[1] = (select auth.uid())::text;
$$;

revoke execute on function public.storage_used() from public, anon;
grant execute on function public.storage_used() to authenticated;

-- Whether a file in the bucket belongs to a public flight and may be read by
-- anyone: the report always, the data folder only when shared. The path is
-- matched exactly, so nothing else under a public flight's folder leaks.
create function public.flight_file_is_public(path text) returns boolean
  language sql stable set search_path = ''
as $$
  select exists (
    select 1 from public.flights f
    where f.is_public
      and f.owner::text = (storage.foldername(path))[1]
      and f.id = (storage.foldername(path))[2]
      and (path = f.owner::text || '/' || f.id || '/report.html'
           or (f.share_data
               and array_length(storage.foldername(path), 1) = 3
               and (storage.foldername(path))[3] = 'data')));
$$;

-- The policies call these as the requesting role, which needs EXECUTE on
-- them; Postgres grants that to everyone by default, but a project set not
-- to expose new objects may not.
grant execute on function public.has_handle() to authenticated;
grant execute on function public.flight_file_is_public(text) to anon, authenticated;
grant execute on function public.storage_quota() to anon, authenticated;

create policy "flights bucket: read your own, and public reports"
  on storage.objects for select
  using (bucket_id = 'flights' and (
    (storage.foldername(name))[1] = (select auth.uid())::text
    or public.flight_file_is_public(name)));

create policy "flights bucket: add to your own folder, within the cap"
  on storage.objects for insert to authenticated
  with check (bucket_id = 'flights'
    and (storage.foldername(name))[1] = (select auth.uid())::text
    and public.storage_used() < public.storage_quota());

create policy "flights bucket: replace your own"
  on storage.objects for update to authenticated
  using (bucket_id = 'flights' and (storage.foldername(name))[1] = (select auth.uid())::text)
  with check (bucket_id = 'flights' and (storage.foldername(name))[1] = (select auth.uid())::text);

create policy "flights bucket: delete your own"
  on storage.objects for delete to authenticated
  using (bucket_id = 'flights' and (storage.foldername(name))[1] = (select auth.uid())::text);

-- ---------- leaving ----------

-- Deletes the caller's account, which cascades to the profile and every
-- flight row. Storage objects cannot be removed from SQL, so the page deletes
-- the files through the Storage API first (cloud.js deleteAccount).
create function public.delete_my_account() returns void
  language sql security definer set search_path = ''
as $$
  delete from auth.users where id = (select auth.uid());
$$;

revoke execute on function public.delete_my_account() from public, anon;
grant execute on function public.delete_my_account() to authenticated;
