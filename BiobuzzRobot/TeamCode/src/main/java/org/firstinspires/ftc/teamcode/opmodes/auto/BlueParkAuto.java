package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** BLUE side of ParkAuto: everything is in ParkAuto.java. */
@Autonomous(name = "AUTO BLUE: park only", group = "Competition", preselectTeleOp = "TeleOp")
public class BlueParkAuto extends ParkAuto {
    @Override
    protected Alliance side() { return Alliance.BLUE; }
}
