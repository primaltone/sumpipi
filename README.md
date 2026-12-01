# SumpPi

## Historical import and reconstruction

The development branch includes a resumable SQLite
historical importer and persistent pump activity
reconstruction.

- [Historical importer](docs/historical-importer.md)
- [Persistent reconstruction](docs/persistent-reconstruction.md)

Actual April 2020 historical validation reproduced
422 pump cycles and 3,618.26 seconds of runtime,
including correct handling of temporary counter
restoration and permanent counter reset.

The full historical archive import remains pending.
