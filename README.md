# M3 policy runner (scratch)

Policy-in-the-loop evaluation for π0.5-DROID on the `neodroid` station.
This project is deliberately outside the shipped `neodroid` workspace: it owns
the openpi client and the evaluation loop, while `neodroid-threepio` remains the
ultra-light control client.

Implementation is being built on the `m3-policy` branch; see the completed
README there for the openpi server/runner commands and the 20-trial protocol.
