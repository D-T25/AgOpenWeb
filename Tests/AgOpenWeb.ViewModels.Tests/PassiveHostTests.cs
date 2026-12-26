// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services.DraftCompensation;
using NSubstitute;

namespace AgOpenWeb.ViewModels.Tests;

[TestFixture, NonParallelizable]
public class PassiveHostTests
{
    private ConfigurationStore _config = null!;
    private MainViewModelBuilder _builder = null!;
    private MainViewModel _vm = null!;

    private DirectoryInfo _directory = null!;

    [TearDown]
    public void CleanUp() => _directory.Delete(true);

    [SetUp]
    public void SetUp()
    {
        ConfigurationStore.SetInstance(_config = new ConfigurationStore());
        _builder = new MainViewModelBuilder();
        _directory = Directory.CreateTempSubdirectory();
        _builder.ConfigurationService.ToolsDirectory.Returns(_directory.FullName);
        _vm = _builder.Build();
        _vm.IsSimulatorEnabled = true;
    }

    private void Command(string cmd, string arg) =>
        PassiveHost.ApplyDrillCommand(_config, _vm.IsSimulatorEnabled, _vm.IsSimulatorDrivingSteering, cmd, arg);

    private void Apply(PassiveSettingsChange change) =>
        _vm.ApplyGpsCycleResult(new GpsCycleResult { PassiveChange = change });

    [Test]
    public void LateLossCannotCancelManualRearm()
    {
        var tool = _config.Tool;
        tool.ContinuousDraftEnabled = true;
        var loss = new PassiveSettingsChange(tool.CapturePassiveArm(), null, null);
        _vm.ApplyGpsCycleResult(new GpsCycleResult { PassiveChange = loss });
        Assert.That(tool.ContinuousDraftEnabled, Is.False);
        tool.ContinuousDraftEnabled = true;
        Apply(loss);
        Assert.That(tool.ContinuousDraftEnabled, Is.True);
    }

    [Test]
    public void OnlyCurrentCalibrationCanSaveOnce()
    {
        Command("sim.preview", "calibrate");
        var first = _config.Simulator.Preview!;
        Command("sim.preview", "off");
        Command("sim.preview", "calibrate");
        var current = _config.Simulator.Preview!;
        var done = current with { Seconds = 1.25, LeftDriftSeconds = 1, RightDriftSeconds = 1.5 };
        Apply(new(null, first, done));
        Assert.That(_config.Simulator.Preview, Is.SameAs(current));
        Assert.That(_config.Simulator.ForProfile(_config), Is.Null);
        Apply(new(null, current, done));
        Apply(new(null, current, done));
        Assert.That(_config.Simulator.ForProfile(_config), Is.Not.Null);
        Assert.That(_config.Simulator.Preview, Is.Null);
        Assert.That(File.Exists(Path.Combine(_directory.FullName, "Calibrations", "passive.json")), Is.True);
        _builder.ConfigurationService.DidNotReceive().SaveProfiles(Arg.Any<string>(), Arg.Any<string>());
    }

    [Test]
    public void DrillCommandsRespectSimulatorAndReceiverLoss()
    {
        var sim = _config.Simulator;
        Command("sim.drill", "10,0,80,2");
        Assert.That(sim.Drill?.BiasCm, Is.EqualTo(10));
        Command("sim.drill", "NaN,0,80,2");
        Assert.That(sim.Drill?.BiasCm, Is.EqualTo(10));
        _config.Tool.ContinuousDraftEnabled = true;
        Command("sim.receiver", "Lost");
        Assert.That(_config.Tool.ContinuousDraftEnabled, Is.False);
        _vm.IsSimulatorEnabled = false;
        Command("sim.drill", "10,0,80,2");
        Assert.That(sim.Drill, Is.Null);
    }

    [Test]
    public void LiveCalibrationNeverStartsSteeringWithoutWheelTap()
    {
        var sim = _config.Simulator;
        _config.Tool.SetToolType("trailing");
        _config.Tool.TrailingHitchLength = 6;
        _config.Tool.CurveCompensation = true;
        _config.Tool.ContinuousDraftEnabled = true;
        PassiveHost.LiveCommand(_config, "measure");
        Assert.That(sim.LiveTest, Is.Null);
        _vm.IsSimulatorEnabled = false;
        _config.Tool.ContinuousDraftEnabled = true;
        PassiveHost.LiveCommand(_config, "measure");
        var first = sim.LiveTest!;
        Assert.That(first, Is.Not.Null);
        var done = first with { Seconds = 1.25, LeftDriftSeconds = 1, RightDriftSeconds = 1.5,
            LeftRecovery = 3, RightRecovery = 2 };
        PassiveHost.LiveCommand(_config, "off");
        Apply(new(null, first, done));
        Assert.That(sim.LiveCalibration, Is.Null);
        PassiveHost.LiveCommand(_config, "measure");
        var current = sim.LiveTest!;
        Apply(new(null, current, done));
        Assert.That(sim.LiveReady(_config), Is.True);
        Assert.That(sim.SavedCalibration, Is.Null);
        Assert.That(sim.Predictive, Is.Null);
        Assert.That(_config.Tool.ContinuousDraftEnabled, Is.False);
        PassiveHost.LiveCommand(_config, "wheel");
        Assert.That(sim.Predictive, Is.Not.Null);
        Apply(new(_config.Tool.CapturePassiveArm(), null, null));
        Assert.That(sim.Predictive, Is.Null);
        Assert.That(_config.Tool.ContinuousDraftEnabled, Is.False);
        Assert.That(sim.LiveReady(_config), Is.True);
    }
}
