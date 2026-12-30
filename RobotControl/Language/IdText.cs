using System.Text.RegularExpressions;

namespace Controller.RobotControl.Language;

/// <summary>
/// Messages are read by people, and an id means nothing to them. Programs link points, grids, cameras and
/// the rest by id, so a message about one easily ends up with it: here it becomes the name, or is left out
/// when the item is gone.
/// </summary>
internal static class IdText
{
    private const string Guid = @"[0-9a-fA-F]{8}-?[0-9a-fA-F]{4}-?[0-9a-fA-F]{4}-?[0-9a-fA-F]{4}-?[0-9a-fA-F]{12}";
    private static readonly Regex Quoted  = new(@"'([^'\s]+)'", RegexOptions.CultureInvariant);
    private static readonly Regex Missing = new($@"(?<what>[A-Z][a-z]+(?: [a-z]+)*) '{Guid}' does not exist", RegexOptions.CultureInvariant);
    private static readonly Regex NotFound = new($@"(?<what>[A-Za-z][a-z]+(?: [a-z]+)*) not found: '?{Guid}'?", RegexOptions.CultureInvariant);
    private static readonly Regex Left    = new($@":? ?'{Guid}'|:? ?\b{Guid}\b", RegexOptions.CultureInvariant);

    public static string Readable(string? message, ISrsNames? names)
    {
        if (string.IsNullOrEmpty(message)) return message ?? "";
        if (names != null)
        {
            message = Quoted.Replace(message, m => NameOf(m.Groups[1].Value, names) is { } name ? $"'{name}'" : m.Value);
            message = Regex.Replace(message, $@"\b{Guid}\b", m => NameOf(m.Value, names) is { } name ? $"'{name}'" : m.Value);
        }
        message = Missing.Replace(message, m => $"The {m.Groups["what"].Value.ToLowerInvariant()} this step uses no longer exists");
        message = NotFound.Replace(message, m => $"The {m.Groups["what"].Value.ToLowerInvariant()} this step uses no longer exists");
        return Left.Replace(message, "");
    }

    private static string? NameOf(string id, ISrsNames names)
    {
        foreach (var kind in Enum.GetValues<SrsRefKind>())
            foreach (var item in names.List(kind))
                if (item.Id == id && !string.IsNullOrWhiteSpace(item.Name)) return item.Name;
        return null;
    }
}
