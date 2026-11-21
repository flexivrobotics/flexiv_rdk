# Security Policy

## Reporting a vulnerability

Please report suspected security vulnerabilities in Flexiv RDK privately by email to
**security@flexiv.com**. Do not open a public GitHub issue, pull request or discussion for them.

Where possible, include:

* the affected RDK version(s), platform, and robot software version;
* a description of the issue and its impact;
* steps or a proof of concept to reproduce it;
* any suggested fix or mitigation.

## Coordinated vulnerability disclosure

We follow a coordinated disclosure process:

1. **Acknowledgement:** we acknowledge receipt of your report within 3 business days.
2. **Assessment:** we confirm whether the issue is a vulnerability, assess its severity, and keep
   you informed of our progress, normally at least every 2 weeks.
3. **Fix and advisory:** we aim to release a fix within 90 days of the report, sooner for critical
   issues. Fixed vulnerabilities are announced in the release notes and, where appropriate, in a
   GitHub security advisory with a CVE identifier.
4. **Disclosure:** please do not disclose the issue publicly until a fix has been released or 90
   days have passed since the report, whichever comes first. If we need more time, we will explain
   why and agree on a new date with you.
5. **Credit:** with your permission, we credit you in the advisory and release notes.

## Supported versions

Security fixes are provided for the latest minor release of this major version line.

| Version   | Supported                                                      |
| --------- | -------------------------------------------------------------- |
| 1.10.x    | Yes                                                            |
| < 1.10.0  | No, once 1.10.0 is released. Please upgrade to the latest 1.10.x |

Fixes are released as new patch or rebuild versions (see [RELEASING.md](RELEASING.md)). Published
release assets are never modified.

## Release signing key

Release tags, and the `SHA256SUMS` file published with every release, are signed with the Flexiv
RDK release signing key. See [RELEASING.md](RELEASING.md#verifying-a-release) for how to verify a
release.

* Public key: [cmake/flexiv_release_key.asc](cmake/flexiv_release_key.asc)
* Fingerprint: `TODO: to be published together with the release signing key`

> **TODO:** the release signing key has not been published yet. Until it is, the key file and the
> fingerprint above are placeholders.

The fingerprint is also set as `FLEXIV_RDK_RELEASE_KEY_FINGERPRINT` in
[CMakeLists.txt](CMakeLists.txt). Always compare the fingerprint of the key you import against the
one published here.

## Deployment security

RDK controls physical machinery. Please read this section before connecting RDK to a robot.

### Use secure connection

RDK communicates with the robot over DDS (RTPS over UDP). Robots running software v3.12 or later
offer **secure connection**, which enables DDS Security on this link:

* The robot only accepts RDK programs that present client credentials it has issued, and each
  program only accepts the robot that issued its credentials, so no other host can impersonate
  the robot.
* All traffic, including robot states, commands and the Safety password, is authenticated and
  encrypted.
* The robot only lets clients publish the client side of the RDK topics, so a client cannot pose
  as the robot towards other clients.

To set up:

1. Enable secure connection on the robot in Flexiv Elements (Settings > Remote mode), and reboot.
   The robot creates its own certificate authority the first time.
2. Export client credentials from the same page, one set per computer, and copy the exported
   folder to the computer running RDK.
3. Pass the folder as the `credentials_dir` argument of `rdk::Robot`.

The credentials folder holds a private key: anyone with a copy can connect to the robot, so keep
it readable by its owner only and never commit it to version control. Resetting the robot's
credentials invalidates every exported copy. The robot's clock must be set, since certificates are
checked against it.

Without secure connection, which is off by default, the link is **neither authenticated nor
encrypted**: any host that can reach the robot's network can discover the robot, read its states,
send it commands and impersonate it, and all traffic can be read and modified on the network path.

### `network_interface_whitelist` is not access control

The `network_interface_whitelist` argument of `rdk::Robot` only selects which **local** network
interface(s) of the computer running RDK are used to find and talk to the robot. RDK then only
talks to robot addresses on the subnets of those interfaces. It does not restrict which remote
hosts on those subnets can talk to the robot or to RDK, and it provides no security: use secure
connection for that.

### Isolate the robot network

Secure connection protects the link, but the robot network should still be isolated, and without
secure connection the network must provide all of the protection:

* Connect the robot to a dedicated network: a dedicated NIC on the RDK computer, or a dedicated
  VLAN, with the robot and the RDK computer as its only hosts where possible.
* Do not connect untrusted hosts to that network segment, and do not bridge or route it to office,
  guest or internet-facing networks.
* Firewall the DDS UDP ports (the RTPS port range, 7400 and above with the default port mapping)
  between the robot network and every other network.
* Keep the operating system of the RDK computer up to date and restrict who can log in to it.

### Safety settings password

The password passed to `rdk::Safety(robot, password)` is the robot's **Elements admin password**,
and it is verified by the robot. It is only needed to change the safety settings:
`rdk::Safety(robot)` reads them without any password. With secure connection the password is
encrypted. Without it, the password travels over the network **in plaintext**, so:

* use `rdk::Safety(robot)` when only reading the safety settings, so that no password is sent;
* only use `rdk::Safety(robot, password)` with secure connection, or on an isolated robot network
  as described above;
* do not reuse the Elements admin password for anything else;
* change it if it may have been exposed.

To protect the password against guessing, the robot locks out every password, the correct one
included, for 1 minute after 5 incorrect ones in a row. After that, each further incorrect password
locks them out again, twice as long each time, up to 15 minutes. The correct password, or 1 hour
without an incorrect one, starts the count over. The lockout applies to all RDK clients together,
and the robot records every incorrect password and every lockout in its log. A lockout you did not
cause means that another host on the robot network tried to guess the password.
