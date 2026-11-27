# OTA Firmware Release 

This document explains the exact release process for publishing a new firmware build for the On2Cook OTA flow that is currently implemented in the Android app.

The current app flow is:

1. App reads current firmware from the device over BLE.
2. App checks Supabase table `firmware_releases` for the latest active release for `ON2COOK_V2`.
3. If the Supabase version is newer, the app shows **Download & Update**.
4. App downloads the `.bin` file from Supabase Storage.
5. App sends the firmware to the device using the existing OTA flow.

---

## 1. Naming format rules

Always keep the firmware version format consistent with the version sent by the device.

### Correct example
- `IN-V9-260402`

### Wrong example
- `1.0.19`

The app compares the numeric part of the version string. So if the device sends:

- Current firmware: `IN-V9-260401`

then the next release should be something like:

- New firmware: `IN-V9-260402`

---

## 2. Generate the new firmware `.bin` file

For every new firmware release:

1. Build the latest firmware from the firmware source code.
2. Export/generate the final OTA `.bin` file.
3. Rename the `.bin` file using the same version naming format.

### Example
If the new version is:

- `IN-V9-260402`

then the file name should be:

- `on2cook_IN-V9-260402.bin`

Do not use old-style names like:
- `firmware.bin`
- `update.bin`
- `on2cook_v1_0_19.bin`

Use the versioned format only.

---

## 3. Upload the new `.bin` file to Supabase Storage

### Bucket name
- `firmware`

### Folder/path inside bucket
- `ota/`

### Example final uploaded object
- `ota/on2cook_IN-V9-260402.bin`

### Final public URL pattern
```text
https://pbdcuxsojomtvspmzgrn.supabase.co/storage/v1/object/public/firmware/ota/on2cook_IN-V9-260402.bin
```

### Important checks
- Bucket name must be exactly: `firmware`
- Bucket should be **Public**
- File path must match exactly
- File name in Storage and file name in the table should match exactly

---

## 4. Update Supabase table

### Table name
- `public.firmware_releases`

The important columns are:

- `device_model`
- `version`
- `file_name`
- `file_path`
- `release_notes`
- `sha256`
- `is_active`
- `created_at`

---

## 5. Recommended release method

Use this method for every new release:

### Step 1
Deactivate old active release for the same device model.

```sql
update public.firmware_releases
set is_active = false
where device_model = 'ON2COOK_V2';
```

### Step 2
Insert the new release row.

```sql
insert into public.firmware_releases
(
  device_model,
  version,
  file_name,
  file_path,
  release_notes,
  sha256,
  is_active
)
values
(
  'ON2COOK_V2',
  'IN-V9-260402',
  'on2cook_IN-V9-260402.bin',
  'ota/on2cook_IN-V9-260402.bin',
  'Bug fixes and OTA improvements',
  'PUT_REAL_SHA256_HERE',
  true
);
```

This is the preferred method because it preserves release history.

---

## 6. Quick update method for editing an existing row

If you want to update one existing row instead of inserting a new one:

```sql
update public.firmware_releases
set
  version = 'IN-V9-260402',
  file_name = 'on2cook_IN-V9-260402.bin',
  file_path = 'ota/on2cook_IN-V9-260402.bin',
  release_notes = 'Bug fixes and OTA improvements',
  is_active = true
where id = 1;
```

Use this only for quick testing. For production releases, prefer the insert-new-row method.

---

## 7. How to generate SHA256

Replace `PUT_REAL_SHA256_HERE` with the real SHA256 of the `.bin` file.

### On Windows PowerShell
```powershell
Get-FileHash .\on2cook_IN-V9-260402.bin -Algorithm SHA256
```

### On macOS / Linux
```bash
sha256sum on2cook_IN-V9-260402.bin
```

Copy the resulting hash into the `sha256` field in Supabase.

---

## 8. Pre-release checklist

Before announcing a new firmware release, verify all of the following:

### Firmware file
- `.bin` file is built successfully
- file name matches the version
- file opens / exists locally
- SHA256 is generated

### Supabase Storage
- bucket name is `firmware`
- bucket is public
- file is uploaded inside `ota/`
- uploaded file path matches table path exactly

### Supabase Table
- `device_model = ON2COOK_V2`
- `version` matches device-style format like `IN-V9-260402`
- `file_name` matches uploaded file exactly
- `file_path` matches uploaded path exactly
- `is_active = true`
- previous active rows for same device model are set to `false`

---

## 9. Final browser test

Before testing in the app, open the public firmware URL in a browser.

### Example
```text
https://pbdcuxsojomtvspmzgrn.supabase.co/storage/v1/object/public/firmware/ota/on2cook_IN-V9-260402.bin
```

If this URL downloads the file successfully, the app download should also work.

If this URL fails:
- bucket name may be wrong
- bucket may not be public
- file path may be wrong
- file may not actually be uploaded

---

## 10. Final app test

After the Supabase update:

1. Connect device to app.
2. Open OTA screen.
3. App reads current firmware from device.
4. App checks Supabase.
5. If Supabase version is newer, app should show:
   - **Download & Update**
6. Tap the button.
7. File should download.
8. Existing OTA flow should begin.
9. If device sends `USE_WIFI`, app will switch to OTA Wi-Fi and upload.

---

## 11. What must always stay aligned

These 4 things must always match each other:

1. Device-reported firmware version  
   Example: `IN-V9-260401`

2. New release version in Supabase  
   Example: `IN-V9-260402`

3. Uploaded file name  
   Example: `on2cook_IN-V9-260402.bin`

4. Table file path  
   Example: `ota/on2cook_IN-V9-260402.bin`

If any of these are mismatched, OTA may fail or the update may not appear.

---

## 12. Example full release flow

Example: releasing firmware `IN-V9-260403`

### A. Build firmware
Generate:
- `on2cook_IN-V9-260403.bin`

### B. Generate SHA256
Example command:
```bash
sha256sum on2cook_IN-V9-260403.bin
```

### C. Upload to Supabase Storage
Upload to:
- bucket: `firmware`
- folder: `ota`
- file: `on2cook_IN-V9-260403.bin`

### D. Deactivate previous row
```sql
update public.firmware_releases
set is_active = false
where device_model = 'ON2COOK_V2';
```

### E. Insert new row
```sql
insert into public.firmware_releases
(
  device_model,
  version,
  file_name,
  file_path,
  release_notes,
  sha256,
  is_active
)
values
(
  'ON2COOK_V2',
  'IN-V9-260403',
  'on2cook_IN-V9-260403.bin',
  'ota/on2cook_IN-V9-260403.bin',
  'Describe changes here',
  'PASTE_REAL_SHA256_HERE',
  true
);
```

### F. Browser test
Open:
```text
https://pbdcuxsojomtvspmzgrn.supabase.co/storage/v1/object/public/firmware/ota/on2cook_IN-V9-260403.bin
```

### G. App test
Verify OTA screen shows the update and starts the download.

---

## 13. Current implementation notes

The current Android OTA implementation expects:

- Supabase project URL: `https://pbdcuxsojomtvspmzgrn.supabase.co`
- bucket: `firmware`
- table: `firmware_releases`
- device model query: `ON2COOK_V2`

If any of these are changed later, the app code must also be updated.

---

## 14. Common mistakes to avoid

### Mistake 1
Using version like:
- `1.0.19`

instead of:
- `IN-V9-260402`

### Mistake 2
Uploading the file with one name but storing a different `file_name` or `file_path` in the table.

### Mistake 3
Keeping the bucket private while the app is trying to download from the public URL.

### Mistake 4
Forgetting to deactivate the old active release.

### Mistake 5
Testing with the wrong project URL or wrong bucket.

---

## 15. Minimum release checklist for team use

Copy this checklist for each firmware release:

- Build latest firmware `.bin`
- Rename file in version format
- Generate SHA256
- Upload to Supabase Storage bucket `firmware/ota`
- Deactivate old `is_active` row
- Insert new `firmware_releases` row
- Verify public URL in browser
- Verify OTA screen shows `Download & Update`
- Run one real OTA update test on device
