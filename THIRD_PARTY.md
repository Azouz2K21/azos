# Third-party software

Software from others that AZOS uses, with its licence. Nothing below is copied into the
repository unless the "In the repository" column says so.

<!-- Unreal Engine image generator (ig/unreal) -->
| Component | Version | Licence | Used by | In the repository |
|---|---|---|---|---|
| Cesium for Unreal | v2.31.0 (UE 5.8 build) | Apache-2.0 | `ig/unreal/AzosIG` (georeference, Google Photorealistic 3D Tiles, sun and sky); downloaded by `ig/unreal/setup.ps1` into `ig/unreal/AzosIG/Plugins/` (ignored by git) | No |
| Unreal Engine | 5.8 | Unreal Engine EULA (not open source) | `ig/unreal/AzosIG` is a project for it; installed by the user through the Epic Games Launcher | No |
| Google Photorealistic 3D Tiles | Map Tiles API | Google Maps Platform Terms of Service; attribution shown on screen | streamed at run time with the user's own key | No |
<!-- end Unreal Engine image generator -->
