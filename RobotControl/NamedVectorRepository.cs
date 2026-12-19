using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text.Json;

namespace Controller.RobotControl.Persistence;

/// <summary>
/// Generic base repository for any named Vector6-derived entity (Point, Tool, …).
/// Handles JSON persistence, full CRUD, and a rolling 10-entry history per item.
/// Subclasses supply the concrete history-entry factory via CreateHistoryEntry().
///
/// Thread-safety: all public CRUD methods and the Items property getter are
/// protected by a single private lock.  WebSocket handler threads (Save/Edit/Delete)
/// and the control-loop thread (Get, Items.TryGetValue via pointRepo.Points) can
/// run concurrently without data corruption.
/// </summary>
public abstract class NamedVectorRepository<TItem, TEntry>
    where TItem  : Vector6, INamedVector, new()
    where TEntry : class
{
    private readonly string _itemsFile;
    private readonly string _historyFile;

    protected readonly JsonSerializerOptions _jsonOptions = new()
    {
        WriteIndented = true,
        PropertyNameCaseInsensitive = true,
    };

    // ── Thread-safety ────────────────────────────────────────────────────────

    private readonly object _lock = new();

    // ── Internal state ───────────────────────────────────────────────────────

    // All internal methods access _items directly; they are always called either
    // from the constructor (single-threaded) or from a public method holding _lock.
    private Dictionary<string, TItem> _items = new();
    private Dictionary<string, List<TEntry>> _history = new();

    // ── Public state ─────────────────────────────────────────────────────────

    /// <summary>
    /// Returns a shallow snapshot copy of the items dictionary.
    /// Callers may enumerate or TryGetValue the returned copy without holding any lock.
    /// </summary>
    public Dictionary<string, TItem> Items
    {
        get { lock (_lock) return new Dictionary<string, TItem>(_items); }
    }

    // ItemsJson is a pre-serialised string whose reference is atomically written
    // under _lock inside SaveItems().  String references in CLR are reference-sized
    // and always written atomically, so reading this property without the lock is
    // memory-safe (the worst case is observing a one-tick-stale value, which is
    // acceptable for status/display use cases).
    public string? ItemsJson { get; private set; }
    public long LastUpdatedUnixMs { get; private set; }

    // ── Constructor ──────────────────────────────────────────────────────────

    protected NamedVectorRepository(string itemsFile, string historyFile)
    {
        _itemsFile   = itemsFile;
        _historyFile = historyFile;
        LoadItems();
        LoadHistory();
    }

    // ── Load / Save ──────────────────────────────────────────────────────────

    private void LoadItems()
    {
        if (!File.Exists(_itemsFile)) { SaveItems(); return; }

        try
        {
            ItemsJson = File.ReadAllText(_itemsFile);
            var list  = JsonSerializer.Deserialize<List<TItem>>(ItemsJson, _jsonOptions) ?? new();

            _items = list
                .Where(i => !string.IsNullOrWhiteSpace(i.Name))
                .ToDictionary(i => i.Name!, i => i);

            // Backfill stable identities for items saved before ids existed, then
            // persist once so the assigned ids stick across restarts.
            bool backfilled = false;
            foreach (var item in _items.Values)
                backfilled |= EnsureIdentity(item, null);
            if (backfilled) SaveItems();
        }
        catch (Exception ex)
        {
            // File exists but is corrupt or invalid — keep it aside for recovery, start fresh
            JsonFiles.QuarantineCorrupt(_itemsFile, ex, GetType().Name);
            _items = new();
            SaveItems();
        }
    }

    protected void SaveItems()
    {
        LastUpdatedUnixMs = NowUnixMs();
        ItemsJson         = JsonSerializer.Serialize(_items.Values.ToList(), _jsonOptions);
        AtomicFile.WriteAllText(_itemsFile, ItemsJson);
    }

    private void LoadHistory()
    {
        if (!File.Exists(_historyFile)) { SaveHistory(); return; }

        try
        {
            var json = File.ReadAllText(_historyFile);
            _history = JsonSerializer.Deserialize<Dictionary<string, List<TEntry>>>(json, _jsonOptions) ?? new();
        }
        catch (Exception ex)
        {
            // File exists but is corrupt or invalid — keep it aside for recovery, start fresh
            JsonFiles.QuarantineCorrupt(_historyFile, ex, GetType().Name);
            _history = new();
            SaveHistory();
        }
    }

    private void SaveHistory()
        => AtomicFile.WriteAllText(_historyFile, JsonSerializer.Serialize(_history, _jsonOptions));

    // ── CRUD ─────────────────────────────────────────────────────────────────

    public TItem SaveItem(string name, Vector6 vector)
    {
        lock (_lock)
        {
            var item = new TItem();
            item.Copy(vector);
            item.Name             = name;
            item.LastUpdatedUnixMs = NowUnixMs();

            if (string.IsNullOrWhiteSpace(item.Name))
                throw new Exception($"{typeof(TItem).Name} must have a Name");

            // Preserve the existing identity when re-teaching a point of the same
            // name (so references survive), otherwise assign a fresh one.
            _items.TryGetValue(item.Name!, out var prior);
            EnsureIdentity(item, prior);

            // Re-teaching replaces the pose but keeps metadata: carry the prior
            // description (and any subclass metadata, e.g. a Tool's 3D model) forward
            // so changing a point's position never wipes the note describing what it's for.
            if (prior != null) CarryForwardMetadata(item, prior);

            _items[item.Name!] = item;
            AppendHistory(item);
            SaveItems();
            SaveHistory();
            return item;
        }
    }

    public void EditItem(string name, Dictionary<string, object?> values)
    {
        lock (_lock)
        {
            if (!_items.TryGetValue(name, out var item))
                throw new Exception($"{typeof(TItem).Name} '{name}' not found");

            ApplyValues(item, values);

            // Rename: move to new key if Name changed
            if (item.Name != name && !string.IsNullOrWhiteSpace(item.Name))
            {
                _items.Remove(name);
                _items[item.Name!] = item;
            }

            item.LastUpdatedUnixMs = NowUnixMs();
            AppendHistory(item);
            SaveItems();
            SaveHistory();
        }
    }

    public void DeleteItem(string name)
    {
        lock (_lock)
        {
            if (_items.Remove(name))
            {
                _history.Remove(name);
                SaveItems();
                SaveHistory();
            }
        }
    }

    public TItem? Get(string name)
    {
        lock (_lock)
        {
            _items.TryGetValue(name, out var item);
            return item;
        }
    }

    /// <summary>
    /// The item with this stable id, or null. Resolves a step's stored id regardless of the
    /// item's current name (rename-proof). Prefer this over <see cref="Get"/> for program links;
    /// Get-by-name stays as a convenience alias (API / human reference).
    /// </summary>
    public TItem? GetById(string? id)
    {
        if (string.IsNullOrWhiteSpace(id)) return null;
        lock (_lock)
        {
            foreach (var item in _items.Values)
                if (item.Id == id) return item;
            return null;
        }
    }

    // ── History ──────────────────────────────────────────────────────────────

    /// <summary>Subclass supplies the concrete history-entry wrapper.</summary>
    protected abstract TEntry CreateHistoryEntry(TItem item);

    // ── Stable identity ────────────────────────────────────────────────────────

    /// <summary>
    /// Give every item a stable id: keep the prior id when re-teaching/replacing an item of the
    /// same name (so program-step links survive), otherwise mint a fresh one. Called on create and
    /// for each item at load (with <paramref name="existing"/> null) to backfill data saved before
    /// ids existed. Returns true when it assigned an id, so the loader knows to persist the backfill.
    /// All named vectors (Point, Tool, Local) now carry an id; subclasses may still override.
    /// </summary>
    protected virtual bool EnsureIdentity(TItem item, TItem? existing)
    {
        if (existing != null && !string.IsNullOrWhiteSpace(existing.Id))
            item.Id = existing.Id;

        if (string.IsNullOrWhiteSpace(item.Id))
        {
            item.Id = Guid.NewGuid().ToString("N");
            return true;
        }
        return false;
    }

    private void AppendHistory(TItem item)
    {
        if (string.IsNullOrWhiteSpace(item.Name)) return;

        if (!_history.ContainsKey(item.Name!))
            _history[item.Name!] = new();

        // Deep-clone via round-trip serialisation
        var clone = JsonSerializer.Deserialize<TItem>(
            JsonSerializer.Serialize(item, _jsonOptions), _jsonOptions)!;

        _history[item.Name!].Insert(0, CreateHistoryEntry(clone));

        // Keep rolling window of 10
        if (_history[item.Name!].Count > 10)
            _history[item.Name!].RemoveAt(10);
    }

    // ── Reflection apply ─────────────────────────────────────────────────────

    /// <summary>
    /// Carry metadata forward when an item is re-taught (a new pose replaces the old): the base
    /// preserves the Description so a re-teach never wipes the note. Subclasses override to preserve
    /// their own metadata too (e.g. ToolRepository keeps the Tool's 3D model). Always call base.
    /// </summary>
    protected virtual void CarryForwardMetadata(TItem fresh, TItem prior)
    {
        fresh.Description = prior.Description;
    }

    protected void ApplyValues(TItem item, Dictionary<string, object?> values)
    {
        // Include properties inherited from Vector6
        var props = typeof(TItem)
            .GetProperties(BindingFlags.Public | BindingFlags.Instance);

        foreach (var kvp in values)
        {
            var prop = props.FirstOrDefault(p =>
                string.Equals(p.Name, kvp.Key, StringComparison.OrdinalIgnoreCase));

            if (prop == null || !prop.CanWrite) continue;

            if (kvp.Value == null)
            {
                prop.SetValue(item, null);
                continue;
            }

            // Unwrap nullable types before converting
            var targetType = Nullable.GetUnderlyingType(prop.PropertyType) ?? prop.PropertyType;

            // Schemaless JSON members (e.g. a Tool's 3D model) aren't IConvertible — assign the
            // JsonNode straight through (parsing a JsonElement / string if that's what arrived).
            if (typeof(System.Text.Json.Nodes.JsonNode).IsAssignableFrom(targetType))
            {
                prop.SetValue(item, kvp.Value switch
                {
                    System.Text.Json.Nodes.JsonNode node => node.DeepClone(),
                    JsonElement el                        => System.Text.Json.Nodes.JsonNode.Parse(el.GetRawText()),
                    string s                              => System.Text.Json.Nodes.JsonNode.Parse(s),
                    _                                     => null,
                });
                continue;
            }

            var converted  = Convert.ChangeType(kvp.Value, targetType);
            prop.SetValue(item, converted);
        }
    }

    // ── Helpers ──────────────────────────────────────────────────────────────

    protected static long NowUnixMs()
        => DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
}
