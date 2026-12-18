# Releasing Flexiv RDK

This document describes how RDK releases are tagged, published and signed, and how users can verify
what they download. For reporting vulnerabilities, see [SECURITY.md](SECURITY.md).

## Policy

1. **Version tags.** A release is tagged `v` followed by `PROJECT_VERSION` in
   [CMakeLists.txt](CMakeLists.txt), e.g. `v1.10`. `CMakeLists.txt` downloads the prebuilt libraries
   from the GitHub release of that tag.

2. **Signed, annotated tags.** The final tag of every release is an annotated tag signed with the
   Flexiv RDK release signing key, on the commit of the release on `v1.x`.

3. **Pre-release, then final release.** A release is first published as a pre-release titled e.g.
   `v1.10 Draft`, so that the CI of the release pull request can download its libraries through the
   same URL as users. While it is a pre-release, its tag may still be moved and its assets
   replaced. Once it is turned into the final release, its tag is never moved, deleted or
   re-created, and its assets (the prebuilt libraries, `SHA256SUMS` and `SHA256SUMS.asc`) are never
   replaced. Any rebuild, even one with no source change, is published as a new version with a new
   tag and a new release.

4. **Signed checksums.** Every release publishes, next to its libraries:
   * `SHA256SUMS`: the SHA-256 of every library, in `sha256sum` format.
   * `SHA256SUMS.asc`: a detached, ASCII-armored GPG signature of `SHA256SUMS` made with the
     release signing key.

5. **Checked-in hashes.** The `lib/*.sha256` files of the release commit contain the SHA-256 of the
   corresponding libraries, so that `CMakeLists.txt` can verify the download even without GPG.

## Release signing key

* Owner: Flexiv RDK Release Signing Key \<github@flexiv.com\>
* Fingerprint: `22E4F4B0C4FD48BCB2C45023D263875A7A675616`
* Public key: [cmake/flexiv_release_key.asc](cmake/flexiv_release_key.asc)

The same fingerprint is set as `FLEXIV_RDK_RELEASE_KEY_FINGERPRINT` in
[CMakeLists.txt](CMakeLists.txt) and published in [SECURITY.md](SECURITY.md#release-signing-key).

The primary key only certifies and is kept offline. Releases are signed with its signing subkey.
Signatures made with any of its signing subkeys verify against the same fingerprint. The secret key
is held only by the release maintainers and is never stored in CI.

## Release steps

The steps use `v1.10` as an example. Replace it with the version being released. Releases of RDK
v1.x are merged into the `v1.x` branch, and those of v2.x into `main`.

1. **Prepare the release branch.** On `release/v1.10`, bump the version in `CMakeLists.txt`
   (`project(... VERSION ...)`), `doc/Doxyfile.in` (`PROJECT_NUMBER`) and the Python package.
   Create a GitHub release with tag `v1.10`, titled `v1.10 Draft` and marked as a pre-release.
   Publish it, since only the assets of a published release can be downloaded without
   authentication. The tag can point at any commit until step 8.

2. **Upload the libraries.** Build the release libraries for every platform and upload them to the
   pre-release:

       gh release upload v1.10 --clobber <libraries>

   Commit their SHA-256 to `lib/*.sha256`. The Linux build also regenerates
   `sbom/flexiv_rdk.cdx.json` and updates `.github/scripts/check_artifacts.sh`. Commit them
   together with the checksums.

3. **Check the uploaded libraries.** Download them back from the pre-release and check them against
   `lib/*.sha256`. Every line must say `OK`:

       gh release download v1.10 -D <dir> -p '*.so' -p '*.dylib' -p '*.dll' -p '*.lib'
       cd <dir> && for f in *; do echo "$(tr -d '[:space:]' < <flexiv_rdk>/lib/$f.sha256)  $f"; done | sha256sum -c

4. **Sign the checksum list.** Generate and sign it over the downloaded files, using
   `scripts/generate_release_checksums.sh` in the library source repository, then upload it:

       export RDK_RELEASE_SIGNING_KEY=22E4F4B0C4FD48BCB2C45023D263875A7A675616
       bash scripts/generate_release_checksums.sh --output-dir <dir>/sums <dir>/*
       gh release upload v1.10 --clobber <dir>/sums/SHA256SUMS <dir>/sums/SHA256SUMS.asc

   The script refuses to run if `RDK_RELEASE_SIGNING_KEY` is not set, and checks the signature it
   just made. If a library is rebuilt after this step, repeat steps 2 to 4.

5. **Check the signed download.** In a new build directory, run `cmake ..`. It must report that
   the signature and the library were verified (see
   [Automatic verification at build time](#automatic-verification-at-build-time)).

6. **Write the release notes** into the pre-release:

       gh release edit v1.10 --notes-file <release notes>

7. **Merge.** Open a pull request from `release/v1.10` to `v1.x`. Its CI downloads the libraries
   from the pre-release through the `v1.10` tag. Squash merge it once CI passes.

8. **Tag the release on `v1.x`.** Move the tag to the squash commit as a signed tag. Use the
   identity of the signing key as the tagger, so that GitHub shows the tag as verified:

       git fetch origin
       git -c user.name="Flexiv Robotics" -c user.email="github@flexiv.com" \
           tag -s -f -u 22E4F4B0C4FD48BCB2C45023D263875A7A675616 v1.10 -m "Flexiv RDK v1.10" origin/v1.x
       git verify-tag v1.10
       git push -f origin refs/tags/v1.10

   Moving the tag does not change the assets, so the signature of step 4 stays valid.

9. **Finalize** the release: give it its final title, and turn it from a pre-release into a
   release. Keep the latest v2.x release marked as the latest release:

       gh release edit v1.10 --title v1.10 --prerelease=false --latest=false

   From now on, the tag and assets of `v1.10` are never changed (see Policy 3).

10. **Verify the published release** from a clean clone, as described below.

## Verifying a release

Import the release signing key and check that its fingerprint matches the one published in
[SECURITY.md](SECURITY.md#release-signing-key):

    gpg --import cmake/flexiv_release_key.asc
    gpg --fingerprint 22E4F4B0C4FD48BCB2C45023D263875A7A675616

Verify the tag:

    git verify-tag vX.Y

Verify the checksum list and the downloaded assets (run in the directory holding the downloads):

    gpg --verify SHA256SUMS.asc SHA256SUMS
    sha256sum --check --ignore-missing SHA256SUMS

On macOS, use `shasum -a 256 --check SHA256SUMS` instead of `sha256sum`.

### Automatic verification at build time

`CMakeLists.txt` verifies the downloaded library against the checked-in `lib/*.sha256` at
configure time, and checks it again right before installing it. It also verifies the library
against the signed `SHA256SUMS` of the same release: it downloads `SHA256SUMS` and
`SHA256SUMS.asc`, verifies the signature with only the committed release key (in a temporary
keyring under the build directory), accepts only a signature by the key with the pinned
fingerprint, and checks that the downloaded library's SHA-256 is the one listed for its file name.

The signature check requires `gpg`, and configuration fails if it is not found. Where `gpg` cannot
be installed, turn the signature check off. The library is then checked against `lib/*.sha256`
only:

    cmake .. -DFLEXIV_RDK_VERIFY_SIGNATURE=OFF
