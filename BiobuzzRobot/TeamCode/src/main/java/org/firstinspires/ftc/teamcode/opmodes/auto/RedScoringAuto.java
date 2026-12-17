package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** RED side of ScoringAuto: everything is in ScoringAuto.java. */
@Autonomous(name = "AUTO RED: score", group = "Competition", preselectTeleOp = "TeleOp")
public class RedScoringAuto extends ScoringAuto {
    @Override
    protected Alliance side() { return Alliance.RED; }
}
