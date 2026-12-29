using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Security.Cryptography;
using System.Text;

namespace UniboxFastBuild
{
    /// <summary>
    /// Compiled hot-path helpers for tools/fast-build.ps1 (C# 5 / PS5 Add-Type
    /// compatible). Loaded from a cached DLL via Add-Type -Path (~ms) because
    /// the PowerShell equivalents cost: fingerprint ~520 ms (enumerate/sort/hash
    /// 724 files), tracking validation ~200-500 ms per call (292 items x
    /// Test-Path/Get-Item).
    /// </summary>
    public static class FastBuildHelper
    {
        private static readonly HashSet<string> Exts = new HashSet<string>(StringComparer.OrdinalIgnoreCase)
        {
            ".cpp", ".c", ".h", ".hpp", ".inl", ".vcxproj", ".props", ".targets"
        };

        private static string Hex(byte[] b)
        {
            StringBuilder sb = new StringBuilder(b.Length * 2);
            for (int i = 0; i < b.Length; i++) sb.Append(b[i].ToString("X2"));
            return sb.ToString();
        }

        private struct Entry
        {
            public long Size;
            public long Ticks;
            public string Hash;
        }

        /// <summary>
        /// Content fingerprint: SHA256 over sorted "fullpath|sha256(content)" lines.
        /// A manifest (path,size,mtimeUtcTicks,hash) caches per-file hashes so
        /// normal builds only hash files that actually changed.
        /// extras are appended AFTER the sorted Unibox set, in the given order.
        /// </summary>
        public static string Fingerprint(string uniboxDir, string[] extras, string manifestPath)
        {
            List<string> files = new List<string>();
            string[] all = Directory.GetFiles(uniboxDir, "*", SearchOption.AllDirectories);
            for (int i = 0; i < all.Length; i++)
            {
                if (Exts.Contains(Path.GetExtension(all[i]))) files.Add(all[i]);
            }
            files.Sort(StringComparer.OrdinalIgnoreCase);
            if (extras != null)
            {
                for (int i = 0; i < extras.Length; i++)
                {
                    if (!string.IsNullOrEmpty(extras[i]) && File.Exists(extras[i])) files.Add(extras[i]);
                }
            }

            Dictionary<string, Entry> manifest = new Dictionary<string, Entry>(StringComparer.OrdinalIgnoreCase);
            if (!string.IsNullOrEmpty(manifestPath) && File.Exists(manifestPath))
            {
                try
                {
                    string[] lines = File.ReadAllLines(manifestPath);
                    for (int i = 0; i < lines.Length; i++)
                    {
                        string line = lines[i];
                        if (line.Length < 5) continue;
                        int p1 = line.IndexOf('|'); if (p1 < 0) continue;
                        int p2 = line.IndexOf('|', p1 + 1); if (p2 < 0) continue;
                        int p3 = line.IndexOf('|', p2 + 1); if (p3 < 0) continue;
                        Entry e = new Entry();
                        e.Size = long.Parse(line.Substring(0, p1));
                        e.Ticks = long.Parse(line.Substring(p1 + 1, p2 - p1 - 1));
                        e.Hash = line.Substring(p2 + 1, p3 - p2 - 1);
                        manifest[line.Substring(p3 + 1)] = e;
                    }
                }
                catch { manifest.Clear(); }
            }

            StringBuilder text = new StringBuilder(files.Count * 160);
            StringBuilder newManifest = new StringBuilder(files.Count * 160);
            SHA256 sha = SHA256.Create();
            bool manifestChanged = false;
            for (int i = 0; i < files.Count; i++)
            {
                string f = files[i];
                FileInfo fi = new FileInfo(f);
                if (!fi.Exists) continue;
                long size = fi.Length;
                long ticks = fi.LastWriteTimeUtc.Ticks;
                string hash;
                Entry old;
                if (manifest.TryGetValue(f, out old) && old.Hash != null && old.Hash.Length == 64
                    && old.Size == size && old.Ticks == ticks)
                {
                    hash = old.Hash;
                }
                else
                {
                    hash = Hex(sha.ComputeHash(File.ReadAllBytes(f)));
                    sha.Initialize();
                    manifestChanged = true;
                }
                text.Append(f).Append('|').Append(hash).Append('\n');
                newManifest.Append(size).Append('|').Append(ticks).Append('|').Append(hash).Append('|').Append(f).Append('\n');
            }
            string fp = Hex(sha.ComputeHash(Encoding.UTF8.GetBytes(text.ToString())));
            if (manifestChanged && !string.IsNullOrEmpty(manifestPath))
            {
                try { File.WriteAllText(manifestPath, newManifest.ToString()); } catch { }
            }
            return fp;
        }

        private static bool ValidateTrackingText(string cmdText, string itemsText, bool skipObjectCheck)
        {
            HashSet<string> src = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            string[] cmdLines = cmdText.Split(new char[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
            for (int i = 0; i < cmdLines.Length; i++)
            {
                string line = cmdLines[i];
                if (line.Length > 1 && line[0] == '^') src.Add(line.Substring(1).ToUpperInvariant());
            }
            string[] items = itemsText.Split(new char[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
            if (items.Length == 0) return false;
            for (int i = 0; i < items.Length; i++)
            {
                string[] parts = items[i].Split(new char[] { ';' }, 2);
                if (parts.Length != 2) return false;
                if (skipObjectCheck) continue;
                if (!src.Contains(parts[0].ToUpperInvariant())) return false;
                FileInfo of = new FileInfo(parts[1]);
                if (!of.Exists || of.Length == 0) return false;
            }
            return true;
        }

        private static readonly string[] Required = new string[]
        {
            "Cl.items.tlog", "CL.command.1.tlog", "CL.read.1.tlog", "CL.write.1.tlog"
        };

        public static bool TrackingValid(string tlogDir, bool ignoreMarker, bool skipObjectCheck)
        {
            try
            {
                if (!ignoreMarker && File.Exists(Path.Combine(tlogDir, "unsuccessfulbuild"))) return false;
                for (int i = 0; i < Required.Length; i++)
                {
                    string p = Path.Combine(tlogDir, Required[i]);
                    if (!File.Exists(p) || new FileInfo(p).Length == 0) return false;
                }
                string cmdText = File.ReadAllText(Path.Combine(tlogDir, "CL.command.1.tlog"));
                string itemsText = File.ReadAllText(Path.Combine(tlogDir, "Cl.items.tlog"));
                return ValidateTrackingText(cmdText, itemsText, skipObjectCheck);
            }
            catch { return false; }
        }

        public static bool TrackingZipValid(string zipPath)
        {
            try
            {
                using (ZipArchive zip = ZipFile.OpenRead(zipPath))
                {
                    Dictionary<string, ZipArchiveEntry> entries = new Dictionary<string, ZipArchiveEntry>(StringComparer.OrdinalIgnoreCase);
                    for (int i = 0; i < zip.Entries.Count; i++)
                    {
                        ZipArchiveEntry e = zip.Entries[i];
                        entries[e.FullName] = e;
                    }
                    for (int i = 0; i < Required.Length; i++)
                    {
                        ZipArchiveEntry e;
                        if (!entries.TryGetValue(Required[i], out e) || e.Length == 0) return false;
                    }
                    string cmdText, itemsText;
                    using (Stream s = entries["CL.command.1.tlog"].Open())
                    using (StreamReader sr = new StreamReader(s))
                        cmdText = sr.ReadToEnd();
                    using (Stream s = entries["Cl.items.tlog"].Open())
                    using (StreamReader sr = new StreamReader(s))
                        itemsText = sr.ReadToEnd();
                    return ValidateTrackingText(cmdText, itemsText, false);
                }
            }
            catch { return false; }
        }
    }
}
