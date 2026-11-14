# World hash contract fix (group2_vision_navigation.wbt)

## Symptom

test_derived_world_matches_its_recorded_hash_and_base failed on a clean
checkout: the recorded derived_world_sha256 was 05b3f60b..., while the checked
out file hashed to bd7c7205... (git blob) and a forced all-CRLF checkout hashed
to df93987e...

## Root cause

The derivation tool rewrites the controller-argument line with a multiline
regular expression whose trailing whitespace class also matched the carriage
return. The replacement wrote the argument without that carriage return, so the
generated file was CRLF everywhere except the argument line, which ended with a
bare LF. The meta recorded the digest of those mixed bytes (05b3f60b). Git
normalises the blob to LF (bd7c7205), so no checkout on any platform could
reproduce the recorded bytes.

## Chosen contract

1. The generator preserves the base file's line ending on the replaced line.
2. The generated world is all-CRLF (the base world is CRLF).
3. .gitattributes pins both the base and the derived world to eol=crlf, so a
   Linux or macOS checkout has the bytes the meta describes.
4. The meta keeps the byte digest and adds a normalised-text digest:

| field | meaning |
| --- | --- |
| derived_world_sha256 | SHA-256 of the current file bytes (CRLF) |
| derived_world_text_sha256 | SHA-256 of the same text with CRLF normalised to LF; platform independent |
| previous_derived_world_sha256 | the digest the previous mixed-byte file had (historical, not used by tests) |
| line_endings | crlf |
| previous_line_endings | description of the mixed form |

## Evidence (measured)

| item | value |
| --- | --- |
| previous world bytes | 2,629,482 bytes, 9,187 CRLF pairs + 1 bare LF, sha256 05b3f60bb58c3565ca97b276611cfdc2ef331a9cb69cac31feedae63a6589a9a |
| new world bytes | 2,629,483 bytes, 9,188 CRLF pairs + 0 bare LF, sha256 df93987e34cd669c2ee07bd109ce6488af1d032708063d4d84479895287ab328 |
| git blob (HEAD) | 2,620,295 bytes, 0 CRLF pairs, sha256 bd7c7205384fda73adb37a5dc7edabc9231e8da6364b87d8fbab4c314be1e741 |
| text equality | LF-normalised new == LF-normalised previous == HEAD blob (byte-identical) |
| migration check | replacing the one argument-line CRLF in the new file with a bare LF reproduces sha256 05b3f60b... exactly |

Only one carriage return changed. The scene, road geometry, signals, vehicles
and driving configuration are textually identical.

The git blob is unchanged: git hash-object with the new attributes returns the
same object id as the committed blob, so the repository content never changed.
Only the checkout representation (CRLF via the pin) and the meta contract did.

## Tests added

* test_derived_world_keeps_its_base_line_endings - a synthetic CRLF base keeps
  CRLF on the rewritten argument line.
* test_the_committed_world_is_exactly_the_generator_output - re-running the
  generator reproduces the committed bytes and the meta digest.
* test_the_previous_world_digest_differs_by_one_carriage_return - the previous
  digest is reconstructed from the new file by dropping that one CR, and the
  text digest matches.
* test_hash_chained_city_assets_are_pinned_to_crlf now also covers the base and
  the derived vision world.

## Effect on history and on driving

* The 22 formal runs at f30067e keep their original records, including
  world_sha256 05b3f60b.... They are records of what was actually run; they are
  not rewritten. Their world is textually identical to the current one, and the
  committed blob is the same object.
* No driving behaviour changed, so no matrix re-run is needed.
* Historical intermediate state at c9aeff8 (superseded by ae56b0f):
  group2_vision_navigation_city_start.wbt and
  group2_vision_navigation_parking_blocked.wbt were not regenerated. Their own
  bytes and derived_world_sha256 are unchanged; their metas now point
  base_world_sha256 at the regenerated parent and keep
  base_world_sha256_previous plus the shared base_world_text_sha256.

The preceding child-world statement describes only the parent-only repair.
The current child files and their byte digests changed in ae56b0f as described
below; their Git blobs and scene text did not change.

## Child worlds (city_start and parking_blocked)

The same class of defect existed in both derived children, with a different
cause: the scene edits were written with bare LF line endings, so each file was
CRLF except for the edited lines. The meta recorded those mixed bytes, which no
checkout could reproduce.

| world | previous bytes | previous sha256 | current bytes | current sha256 |
| --- | --- | --- | --- | --- |
| group2_vision_navigation_city_start.wbt | 2,629,566 (3 bare LF) | 3d87bf4a1e8eb9b6b9b880f7d697f6cbe2fdd2a9b903bbd9b3305ad1f7e47ce5 | 2,629,569 (0 bare LF) | ebcca5237fbf8a44117d99365f310fafd41b5606255a05000cd6757c24da9498 |
| group2_vision_navigation_parking_blocked.wbt | 2,629,642 (8 bare LF) | 98702e10f5fd6af8b7eb1d430272ee5dba446ef2257061aa1f1181d96fe02b32 | 2,629,650 (0 bare LF) | 9d471c67b3f6957ed6dd22084a3dee5292097ad3cf975827a36118af4450488d |

The bare-LF lines are recorded in each meta as previous_bare_lf_lines:
city_start 9131, 9132, 9136 (the two pose lines and the controller argument);
parking_blocked 9116-9122 and 9143 (the inserted occupant block and the
controller argument). Converting exactly those lines back to LF reproduces the
previous digest, and the LF-normalised text is identical to the current text, so
the scene, poses, obstacle and controller argument are unchanged.

The contract is the same as the parent: all-CRLF files, pinned in .gitattributes,
and a meta that keeps the byte digest, the normalised-text digest, the previous
digest and the list of lines whose terminator changed.

### Parent-child equivalence

For each child the parent text and the child text were compared line by line:

* city_start differs from group2_vision_navigation.wbt by exactly two replaced
  lines (the ego translation and rotation declared in changed_lines); the line
  count is identical.
* parking_blocked differs from the parent by exactly the seven inserted lines of
  DEF DERIVED_BAY_OCCUPANT and its blank line; removing them yields the parent
  text byte for byte.

Both checks are now tests, together with the hash/pin checks and the legacy
digest reconstruction.
