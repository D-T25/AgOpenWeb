// SPDX-License-Identifier: Apache-2.0
using System.Text.Json.Serialization;
using AgOpenWeb.Models.State;

namespace AgOpenWeb.RemoteServer;

[JsonSourceGenerationOptions(PropertyNamingPolicy = JsonKnownNamingPolicy.CamelCase)]
[JsonSerializable(typeof(BackingObservation))]
internal partial class BackingJsonContext : JsonSerializerContext { }
