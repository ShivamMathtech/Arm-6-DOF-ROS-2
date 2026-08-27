# Security policy

Report vulnerabilities privately to the repository owner. Never commit secrets, device keys, DDS governance files, certificates, or vendor credentials.

ROS 2 discovery is not a security boundary. Production deployments should use network segmentation, authenticated update channels, least-privilege hosts, SROS2/DDS Security identities and permissions, certificate rotation, allowlisted operator stations, and audited configuration changes. Keep safety networks independent from general-purpose ROS traffic.
