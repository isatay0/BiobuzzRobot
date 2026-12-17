package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** BLUE side of ScoringAuto: everything is in ScoringAuto.java. */
@Autonomous(name = "AUTO BLUE: score", group = "Competition", preselectTeleOp = "TeleOp")
public class BlueScoringAuto extends ScoringAuto {
    @Override
    protected Alliance side() { return Alliance.BLUE; }
}
