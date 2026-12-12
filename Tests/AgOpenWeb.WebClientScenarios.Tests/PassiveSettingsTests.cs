// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.WebClientScenarios.Tests;

[TestFixture, NonParallelizable]
public sealed class PassiveSettingsTests
{
    [Test]
    public async Task Passive_settings_round_trip_in_browser_and_show_inches_or_centimeters()
    {
        string root = Path.Combine(Path.GetTempPath(), "aow-passive-config-" + Guid.NewGuid().ToString("N"));
        try
        {
            await using var browsers = await Browsers.StartAsync();
            await using var rig = await WebClientRig.StartAsync(root);
            Assert.That(await rig.SetUpJobAsync(), Is.Null);
            await using var screen = await Screen.OpenAsync(browsers, rig, Device.Tablet10, "Passive settings");
            Assert.That(await screen.WaitReadyAsync(), Is.True);
            Assert.That(await screen.WaitForAsync("iHoldControl && isMetric()", 10000), Is.True);
            var page = screen.Page;
            await page.Locator("#ln-vehicle").TapAsync();
            await page.Locator("#vth-toolconfig").TapAsync();
            await page.Locator("#toolcfg [data-tab='tcs-passive']").TapAsync();

            const string enabled = "tool.continuousDraftEnabled";
            var toggle = page.Locator($"#tcs-passive button[data-key='{enabled}']");
            Assert.That(await toggle.TextContentAsync(), Is.EqualTo("Off"));
            await toggle.TapAsync();
            Assert.That(await screen.WaitForAsync("document.querySelector('#tcs-passive .cfg-tgl').classList.contains('active')", 5000), Is.True);
            Assert.That(await rig.ReadAsync(() => rig.Store.Tool.ContinuousDraftEnabled), Is.True);
            await toggle.TapAsync();
            Assert.That(await screen.WaitForAsync("!document.querySelector('#tcs-passive .cfg-tgl').classList.contains('active')", 5000), Is.True);
            Assert.That(await rig.ReadAsync(() => rig.Store.Tool.ContinuousDraftEnabled), Is.False);

            var settings = new (string Key, string Cm, double Meters, double Inches)[]
            {
                ("implementGpsAntennaForeAft", "-25.4", -.254, -10),
                ("implementGpsAntennaRight", "12.7", .127, 5),
                ("implementGpsAntennaHeight", "127", 1.27, 50),
                ("draftMaximumOffsetMeters", "50.8", .508, 20),
            };
            string Selector(string key) => $"#tcs-passive input[data-key='tool.{key}']";
            foreach (var (key, cm, _, _) in settings)
            {
                var input = page.Locator(Selector(key));
                await input.FillAsync(cm);
                await input.PressAsync("Tab");
            }

            double[] stored = await rig.ReadAsync(() => new[] { rig.Store.Tool.ImplementGpsAntennaForeAft,
                rig.Store.Tool.ImplementGpsAntennaRight, rig.Store.Tool.ImplementGpsAntennaHeight,
                rig.Store.Tool.DraftMaximumOffsetMeters });
            Assert.That(stored, Is.EqualTo(settings.Select(x => x.Meters)).Within(0.00001));
            await rig.ReadAsync(() => { rig.Store.IsMetric = false; return 0; });
            Assert.That(await screen.WaitForAsync("!isMetric()", 5000), Is.True);
            foreach (var (key, _, _, inches) in settings)
            {
                string input = $"Number(document.querySelector(\"{Selector(key)}\").value)";
                Assert.That(await screen.WaitForAsync(FormattableString.Invariant($"Math.abs({input} - ({inches})) < 0.001"), 5000), Is.True, key);
            }
        }
        finally
        {
            try { Directory.Delete(root, true); } catch (IOException) { }
        }
    }
}
