# Component identity

The 15 supported graph IDs are also assembly instance IDs. They are used by
Model Builder, the assembly tree, QtQuick3D picking and experiment references.
Replacing a definition leaves the instance ID unchanged. A definition has its
own ID and parameter revision; a custom component receives a new user UUID.

Old schema-1 projects without `engineering` resolve a lazy baseline assembly.
Reading an old project does not rewrite it. On an engineering edit the complete
assembly is persisted. Earlier experiment hashes are checked against the raw
stored definition, so newly introduced optional model defaults do not alter them.
