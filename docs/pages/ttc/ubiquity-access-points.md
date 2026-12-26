# Ubiquity APs

In order to remotely operate the rover, we use Ubiquity APs.

Specifically:

- LiteAP AC (basestation)
- Rocket 5AC Lite (rover)

## SSH Access

???+ danger "Warning: Danger Ahead"

    If you do not have significant linux experience, please do not mess with this.
    It is **VERY** easy to completely brick the device if you do not know exactly what you're doing.

    If you are even contemplating using an LLM for this, stop and ask someone else.

You are able to ssh into the APs to get lower-level access to them.
You can ssh in using the username `scrb` and the AP password, however it is recommended that you copy over your ssh key to make things easier.

!!! warning inline end "Supported Key Types"

    Only RSA keys(1) are supported.
    Although the AP uses a dropbear version which supports ed25519 keys, you cannot go and edit `/etc/dropbear/authorized_keys` manually.
    This is because that file is regenerated on every boot.
    { .annotate }

    1. or the legacy DSS/DSA keys, but you should not be using those.

Here are the steps to add an ssh key:

1. Log in to the web UI
2. Go to the "Services" page
3. Under the "SSH Server" section, press the "Edit" button beside "Authorized Keys"
4. Upload your public key file

### Older Firmware Versions

!!! info inline end

    The information here is no longer particularly relevant, however I'm keeping it for the sake of posterity.

Older firmware versions also had some additional quirks that are no longer present in the newer firmware versions.
I don't know in which firmware version this changed, and I'm too lazy to go and check.

In the older firmware versions, you needed to set `HostkeyAlgorithms` to `ssh-rsa` and `PubkeyAcceptedAlgorithms` to `ssh-rsa`,
otherwise it would reject any connections.
