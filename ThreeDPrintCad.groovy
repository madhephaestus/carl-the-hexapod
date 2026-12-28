import com.neuronrobotics.bowlerstudio.creature.ICadGenerator
import com.neuronrobotics.bowlerstudio.creature.MobileBaseCadManager
import com.neuronrobotics.bowlerstudio.physics.TransformFactory
import com.neuronrobotics.bowlerstudio.vitamins.Vitamins
import com.neuronrobotics.sdk.addons.kinematics.DHLink
import com.neuronrobotics.sdk.addons.kinematics.DHParameterKinematics
import com.neuronrobotics.sdk.addons.kinematics.VitaminLocation
import com.neuronrobotics.sdk.addons.kinematics.MobileBase
import com.neuronrobotics.sdk.addons.kinematics.math.TransformNR

import eu.mihosoft.vrl.v3d.CSG
import eu.mihosoft.vrl.v3d.Cube
import eu.mihosoft.vrl.v3d.Cylinder
import eu.mihosoft.vrl.v3d.Sphere
import eu.mihosoft.vrl.v3d.Vector3d
import eu.mihosoft.vrl.v3d.Transform
import eu.mihosoft.vrl.v3d.Plane
import eu.mihosoft.vrl.v3d.Polygon
import eu.mihosoft.vrl.v3d.ext.org.poly2tri.PolygonUtil
import com.neuronrobotics.manifold3d.CSGManifold3d
import com.neuronrobotics.sdk.common.Log
import javafx.scene.transform.Affine
import javafx.scene.paint.Color


class SliceProfileExtrusion {
	CSG requireGeometry(CSG shape) {
		if (shape == null || shape.getTriCount() == 0)
			throw new IllegalStateException("Slice extrusion returned no geometry")
		return shape
	}

	CSG build(List profiles, double length, CSGManifold3d backend,
			Closure extrude = { profile, depth -> extrudeProfile(profile, depth) },
			Closure combine = { a, b, subtract, engine -> subtract ? engine.difference(a, b) : engine.union(a, b) }) {
		if (profiles == null || profiles.isEmpty())
			throw new IllegalArgumentException("Cannot extrude an empty slice")
		if (!Double.isFinite(length) || length <= 0)
			throw new IllegalArgumentException("Slice extrusion depth must be finite and positive")
		def rings = profiles.collect { profile ->
			def points = profile.getPoints()
			double area = 0
			for (int j = 0; j < points.size(); j++) {
				def a = points[j]
				def b = points[(j + 1) % points.size()]
				area += a.x * b.y - b.x * a.y
			}
			if (points.size() < 3 || !Double.isFinite(area) || area == 0)
				throw new IllegalArgumentException("Invalid slice contour")
			[area: area, profile: area > 0 ? profile : profile.flipped()]
		}.sort { a, b -> Math.abs(b.area) <=> Math.abs(a.area) }
		if (rings[0].area < 0)
			throw new IllegalArgumentException("Slice has no enclosing exterior contour")
		CSG channel = requireGeometry(extrude(rings[0].profile, length))
		// Enclosing contours precede holes and nested islands;
		for (int i = 1; i < rings.size(); i++) {
			CSG solid = requireGeometry(extrude(rings[i].profile, length))
			channel = requireGeometry(combine(channel, solid, rings[i].area < 0, backend))
		}
		return channel
	}

	CSG extrudeProfile(Polygon profile, double length) {
		// Build caps and sides explicitly; propagate triangulation errors instead of returning a placeholder cube;
		Transform rise = new Transform().movez(length)
		def faces = []
		for (Polygon triangle : PolygonUtil.triangulatePolygon(profile)) {
			faces.add(triangle.flipped())
			faces.add(triangle.transformed(rise))
		}
		def bottom = profile.getPoints()
		def top = profile.transformed(rise).getPoints()
		for (int i = 0; i < bottom.size(); i++) {
			int next = (i + 1) % bottom.size()
			faces.add(Polygon.fromPoints([bottom[next], top[i], bottom[i]]))
			faces.add(Polygon.fromPoints([bottom[next], top[next], top[i]]))
		}
		return requireGeometry(new CSG(faces))
	}
}

class ServoInsertionCutter {
	final SliceProfileExtrusion profileExtrusion = new SliceProfileExtrusion()
	ArrayList<CSG> build(CSG servo, Closure flangeEdge, Closure slice = { solid, plane, backend -> backend.sliceAtZero(solid, plane, 0d) },
			Closure extrude = { profile, length -> profileExtrusion.extrudeProfile(profile, length) },
			Closure combine = { a, b, subtract, backend -> subtract ? backend.difference(a, b) : backend.union(a, b) }) {
		String stage = "mounting flange endpoint"
		try {
			double length = flangeEdge()
			if (!Double.isFinite(length) || length <= 0)
				throw new IllegalArgumentException("Servo mounting flange endpoint must be finite and positive: " + length)
			// This library maps local +Z to world +X with rotY(-90);
			Transform plane = new Transform().rotY(-90)
			stage = "YZ slice at X=0"
			def backend = new CSGManifold3d()
			def profiles = slice(servo, plane, backend)
			if (profiles == null || profiles.isEmpty())
				throw new IllegalArgumentException("Empty servo slice: YZ plane at X=0 produced no contours")
			stage = "slice contour extrusion"
			CSG channel = profileExtrusion.build(profiles, length, backend, extrude, combine)
			stage = "channel placement"
			channel = requireGeometry(channel.transformed(plane))
			stage = "subtract servo from extrusion"
			CSG clearance = requireGeometry(combine(channel, servo, true, backend))
			Log.debug("Servo insertion cutter: " + profiles.size() + " YZ contours at X=0; +X extrusion=" + length
				+ "; servo triangles=" + servo.getTriCount() + "; channel triangles=" + channel.getTriCount()
				+ "; clearance triangles=" + clearance.getTriCount() + "; returning two separate objects")
			return [servo, clearance]
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			reportFailure("Servo insertion cutter failed during " + stage + "; retaining servo-only hole geometry", error)
			return [servo]
		}
	}

	double mountingFlangeEdge(Map dimensions) {
		double thin = dimensions.servoThinDimentionThickness
		double thick = dimensions.servoThickDimentionThickness
		double flange = dimensions.flangeLongDimention
		if (![thin, thick, flange].every { Double.isFinite(it) && it > 0 } || flange < thick)
			throw new IllegalArgumentException("Invalid servo body or mounting flange dimensions: " + [thin, thick, flange])
		// Match servoFactory's shaft origin; rotz(90) maps its +Y flange edge to +X;
		return thin / 2 + (flange - thick) / 2
	}

	void reportFailure(String message, Throwable error) {
		int previousLevel = Log.getMinimumPrintLevel()
		Log.enableErrorPrint()
		Log.setMinimumPrintLevel(Math.min(previousLevel, Log.getMinimumPrintLevel()))
		Log.error(message)
		Log.error(error)
	}

	private CSG requireGeometry(CSG solid) {
		if (solid == null || solid.getTriCount() == 0)
			throw new IllegalStateException("Geometry operation returned no polygons")
		return solid
	}


}

class ServoMountingScrews {
	double dimension(Map configuration, String name) {
		if (!(configuration[name] instanceof Number))
			throw new IllegalArgumentException("Missing numeric vitamin configuration: " + name)
		double value = configuration[name].doubleValue()
		if (!Double.isFinite(value) || value <= 0)
			throw new IllegalArgumentException("Invalid vitamin configuration " + name + "=" + value)
		return value
	}

	List<VitaminLocation> update(def holder, VitaminLocation servo, String limbName, int limbIndex, int linkNumber,
			double servoRotation, String screwType, String screwSize, Map servoDimensions, Map screwDimensions,
			double flangeEdge, double sideClearance, double axisZOffset, double headFaceOffset) {
		if (limbIndex < 0 || linkNumber < 0)
			throw new IllegalArgumentException("Screw naming requires the owning limb index and link number")
		if (![sideClearance, axisZOffset, headFaceOffset].every { Double.isFinite(it) } || sideClearance < 0)
			throw new IllegalArgumentException("Invalid mounting screw placement offsets")
		double headDiameter = dimension(screwDimensions, "headDiameter")
		double headHeight = dimension(screwDimensions, "headHeight")
		double halfSpacing = (dimension(servoDimensions, "servoThinDimentionThickness") + headDiameter) / 2 + sideClearance
		double z = -dimension(servoDimensions, "flangeThickness") / 2 + axisZOffset
		String prefix = "servoMount/" + limbName + "/link-" + linkNumber + "/" + servo.getName() + "/"
		def desired = [-1, 1].collect { side ->
			String name = prefix + "limb-" + limbIndex + (side < 0 ? "/minusY" : "/plusY")
			// Screw shaft points along local -Z; head top is at +headHeight;
			Transform local = new Transform().rotY(-90)
				.move(flangeEdge - headHeight + headFaceOffset, side * halfSpacing, z)
				.rotz(servoRotation - 90)
			Transform pose = TransformFactory.nrToCSG(servo.getLocation()).apply(local)
			[name: name, pose: TransformFactory.csgToNR(pose)]
		}
		List<VitaminLocation> result = []
		boolean wasPaused = holder.isPauseEvents()
		holder.setPauseEvents(true)
		try {
			for (def target : desired) {
				VitaminLocation screw = holder.getVitamins().find { it.getName() == target.name }
				if (screw == null) {
					screw = new VitaminLocation(false, target.name, screwType, screwSize, target.pose)
					screw.setFrame(servo.getFrame())
					holder.addVitamin(screw)
				} else {
					if (screw.getType() != screwType) screw.setType(screwType)
					if (screw.getSize() != screwSize) screw.setSize(screwSize)
					if (screw.isScript()) screw.setScript(false)
					if (screw.getFrame() != servo.getFrame()) screw.setFrame(servo.getFrame())
					if (screw.getLocation().getXml() != target.pose.getXml()) screw.setLocation(target.pose)
				}
				result.add(screw)
			}
			// Remove this pair's previous index-based names after limb reordering;
			for (def stale : holder.getVitamins().findAll { it.getName().startsWith(prefix) && !desired.any { target -> target.name == it.getName() } })
				holder.removeVitamin(stale)
		} finally {
			holder.setPauseEvents(wasPaused)
		}
		Log.debug("Servo mounting screws: " + result.collect { it.getName() } + "; " + screwType + " " + screwSize
			+ "; head face X=" + (flangeEdge + headFaceOffset) + "; Y=+/-" + halfSpacing + "; Z=" + z)
		return result
	}
}

class ServoLidFit {
	final SliceProfileExtrusion profileExtrusion = new SliceProfileExtrusion()

	CSG build(CSG uncutLid, double outset,
			Closure slice = { solid, plane, offset, backend -> backend.sliceAtZero(solid, plane, offset) }) {
		if (!Double.isFinite(outset) || outset < 0)
			throw new IllegalArgumentException("Lid fit outset must be finite and nonnegative")
		double bottom = uncutLid.getMinX()
		double top = uncutLid.getMaxX()
		double depth = top - bottom
		if (!Double.isFinite(depth) || depth <= 0)
			throw new IllegalArgumentException("Lid fit requires a finite positive depth")
		// Sample inside the cap by the kernel's plane tolerance; re-anchor the profile at the exact bottom;
		double sampleX = bottom + Math.min(Plane.getEPSILON(), depth / 2)
		if (!(sampleX > bottom && sampleX < top))
			throw new IllegalArgumentException("No representable interior plane for lid fit slice")
		Transform plane = new Transform().rotY(-90).movex(bottom)
		Transform samplePlane = new Transform().rotY(-90).movex(sampleX)
		def backend = new CSGManifold3d()
		def profiles = slice(uncutLid, samplePlane, outset, backend)
		if (profiles == null || profiles.isEmpty())
			throw new IllegalArgumentException("Empty lid fit slice: YZ plane at bottom X=" + bottom)
		CSG fit = profileExtrusion.requireGeometry(profileExtrusion.build(profiles, depth, backend).transformed(plane))
		Log.debug("Servo lid fit extents: blank Y=[" + uncutLid.getMinY() + "," + uncutLid.getMaxY()
			+ "]; blank Z=[" + uncutLid.getMinZ() + "," + uncutLid.getMaxZ()
			+ "]; fit Y=[" + fit.getMinY() + "," + fit.getMaxY() + "]; fit Z=[" + fit.getMinZ() + "," + fit.getMaxZ() + "]")
		fit.setIsHole(true)
		fit.getStorage().set("servo-lid-fit", true)
		Log.debug("Servo lid fit: bottom X=" + bottom + "; +X depth=" + depth + "; outset=" + outset
			+ "; contours=" + profiles.size() + "; triangles=" + fit.getTriCount() + "; internal hole")
		return fit
	}
}

class ChamferedBoxGeometry {
	CSG build(double width, double depth, double height, double chamfer) {
		if (![width, depth, height].every { Double.isFinite(it) && it > 0 }
				|| !Double.isFinite(chamfer) || chamfer < 0 || 2 * chamfer >= Math.min(width, Math.min(depth, height)))
			throw new IllegalArgumentException("Invalid chamfered box dimensions or chamfer")
		if (chamfer == 0) return new Cube(width, depth, height).toCSG()
		CSG box = new CSGManifold3d().hull(
			new Cube(width - 2 * chamfer, depth, height - 2 * chamfer).toCSG(),
			new Cube(width, depth - 2 * chamfer, height - 2 * chamfer).toCSG(),
			new Cube(width - 2 * chamfer, depth - 2 * chamfer, height).toCSG())
		if (box == null || box.getTriCount() == 0)
			throw new IllegalStateException("Chamfered box returned no geometry")
		return box
	}
}

class HornHolderBar {
	final ChamferedBoxGeometry boxGeometry = new ChamferedBoxGeometry()

	CSG build(double side, double offsetX, double height, double holderTop, double chamfer, double thetaRadians,
			TransformNR hornPose, TransformNR inverseDh, Affine holderFrame, Color color) {
		if (!Double.isFinite(offsetX) || !Double.isFinite(height) || height <= 0 || !Double.isFinite(holderTop) || !Double.isFinite(thetaRadians))
			throw new IllegalArgumentException("Invalid horn-holder bar offset or height")
		if (holderFrame == null)
			throw new IllegalArgumentException("Link bar requires the horn-holder manipulator")
		// CSG positive Z rotation has the opposite sign to DH theta;
		CSG bar = boxGeometry.build(side, side, height, chamfer)
			.toZMax().movez(holderTop).movex(offsetX)
			.rotz(-Math.toDegrees(thetaRadians))
			.transformed(TransformFactory.nrToCSG(hornPose))
			.transformed(TransformFactory.nrToCSG(inverseDh))
		bar.setManipulator(holderFrame)
		bar.setColor(color)
		bar.setIsHole(false)
		bar.setIsWireFrame(false)
		bar.setManufacturing({ CSG incoming -> incoming })
		bar.getStorage().set("servo-link-bar", true)
		return bar
	}
}

class ServoSupportBlock {
	final ChamferedBoxGeometry boxGeometry = new ChamferedBoxGeometry()
	final ServoMountingScrews dimensions

	ServoSupportBlock(ServoMountingScrews dimensions) {
		this.dimensions = dimensions
	}

	CSG build(Map configuration, double clearance, double chamfer, double flangeEdge) {
		if (!Double.isFinite(clearance) || clearance < 0 || !Double.isFinite(chamfer) || chamfer < 0 || !Double.isFinite(flangeEdge))
			throw new IllegalArgumentException("Invalid support block clearance, chamfer or flange edge")
		double width = dimensions.dimension(configuration, "servoThinDimentionThickness") + 2 * clearance
		double depth = dimensions.dimension(configuration, "flangeLongDimention") - chamfer
		double front = flangeEdge - chamfer
		double height = dimensions.dimension(configuration, "servoShaftSideHeight") + clearance
		double top = dimensions.dimension(configuration, "bottomOfFlangeToTopOfBody") - dimensions.dimension(configuration, "flangeThickness")
		CSG block = boxGeometry.build(width, depth, height, chamfer)
		block = block.toZMax().movez(top).movey(front - depth / 2)
		Log.debug("Servo support block: native XYZ dimensions=[" + width + "," + depth + "," + height
			+ "]; top Z=" + top + "; center X=0; front Y=" + front + "; flange end Y=" + flangeEdge + "; chamfer=" + chamfer)
		return block
	}
}

class ServoScrewSupport {
	CSG requireGeometry(CSG shape, String stage) {
		if (shape == null || shape.getTriCount() == 0)
			throw new IllegalStateException("Servo screw support " + stage + " returned no geometry")
		return shape
	}

	CSG parabolicCap(double radius, double height, int faces, int profileSteps) {
		if (!Double.isFinite(radius) || radius <= 0 || !Double.isFinite(height) || height <= 0 || faces < 3 || profileSteps < 2)
			throw new IllegalArgumentException("Invalid parabolic cap dimensions or resolution")
		List<Vector3d> points = [new Vector3d(0, 0, -height)]
		for (int step = 1; step <= profileSteps; step++) {
			double fraction = step / (double) profileSteps
			double r = radius * fraction
			// Revolve z = height * ((r/radius)^2 - 1); base at Z=0 and tip toward -Z;
			double z = height * (fraction * fraction - 1)
			for (int side = 0; side < faces; side++) {
				double angle = 2 * Math.PI * side / faces
				points.add(new Vector3d(r * Math.cos(angle), r * Math.sin(angle), z))
			}
		}
		return requireGeometry(new CSGManifold3d().hull(points), "parabolic cap")
	}

	CSG build(CSG servo, List screws, double lidThickness, double diameterAllowance, int faces,
			double coneHeightRadiusRatio, int profileSteps, List<CSG> blocks = [], double opacity = 1, List<CSG> lidKeepaways = []) {
		if (screws.size() != 2 || !Double.isFinite(lidThickness) || lidThickness <= 0
				|| !Double.isFinite(diameterAllowance) || diameterAllowance <= 0
				|| !Double.isFinite(coneHeightRadiusRatio) || coneHeightRadiusRatio <= 0 || faces < 3 || profileSteps < 2)
			throw new IllegalArgumentException("Invalid servo screw support dimensions")
		if (!Double.isFinite(opacity) || opacity < 0 || opacity > 1)
			throw new IllegalArgumentException("Support opacity must be between 0 and 1")
		List<CSG> pieces = []
		def cylinderLengths = []
		def coneHeights = []
		for (def screw : screws) {
			double radius = (screw.headDiameter + diameterAllowance) / 2
			double cylinderLength = screw.boltLength - lidThickness
			if (!Double.isFinite(cylinderLength) || cylinderLength <= 0)
				throw new IllegalArgumentException("Screw boltLength must exceed lid thickness: " + screw.boltLength + " <= " + lidThickness)
			double coneHeight = radius * coneHeightRadiusRatio
			double lidBottom = screw.headHeight - lidThickness
			CSG cylinder = new Cylinder(radius, radius, cylinderLength, faces).toCSG().toZMax().movez(lidBottom)
			CSG cap = parabolicCap(radius, coneHeight, faces, profileSteps).movez(lidBottom - cylinderLength)
			pieces.add(requireGeometry(cylinder.transformed(screw.pose), "cylinder placement"))
			pieces.add(requireGeometry(cap.transformed(screw.pose), "cap placement"))
			cylinderLengths.add(cylinderLength)
			coneHeights.add(coneHeight)
		}
		def backend = new CSGManifold3d()
		CSG support = requireGeometry(backend.hull(pieces as CSG[]), "combined hull")
		for (CSG block : blocks)
			support = requireGeometry(backend.union(support, block), "support block union")
		support = requireGeometry(backend.difference(support, servo), "servo subtraction")
		for (def screw : screws)
			support = requireGeometry(backend.difference(support, screw.solid), "screw subtraction")
		for (CSG keepaway : lidKeepaways)
			support = requireGeometry(backend.difference(support, keepaway), "lid keepaway subtraction")
		support.setColor(Color.color(Color.PURPLE.getRed(), Color.PURPLE.getGreen(), Color.PURPLE.getBlue(), opacity))
		support.setIsHole(false)
		support.getStorage().set("servo-screw-support", true)
		Log.debug("Servo screw support: cylinder lengths=" + cylinderLengths + "; cone heights=" + coneHeights
			+ "; blocks=" + blocks.size() + "; lid keepaways subtracted=" + lidKeepaways.size() + "; opacity=" + opacity + "; triangles=" + support.getTriCount() + "; purple solid; servo and two screws subtracted")
		return support
	}
}

class ServoLidChamfer {
	List<Vector3d> outline(Polygon profile) {
		List<Vector3d> points = new ArrayList<>(profile.getPoints())
		boolean changed = true
		while (changed && points.size() > 3) {
			changed = false
			for (int i = 0; i < points.size(); i++) {
				def a = points[(i + points.size() - 1) % points.size()]
				def b = points[i]
				def c = points[(i + 1) % points.size()]
				double dx = c.x - a.x
				double dy = c.y - a.y
				double span = Math.hypot(dx, dy)
				if (span == 0) continue
				double distance = Math.abs(dx * (b.y - a.y) - dy * (b.x - a.x)) / span
				double projection = (b.x - a.x) * dx + (b.y - a.y) * dy
				// Remove redundant triangulation vertices within the kernel's plane tolerance;
				if (distance <= Plane.getEPSILON() && projection >= 0 && projection <= span * span) {
					points.remove(i)
					changed = true
					break
				}
			}
		}
		return points
	}

	CSG build(CSG lid, double length, int faces) {
		if (!Double.isFinite(length) || length < 0 || faces < 3)
			throw new IllegalArgumentException("Invalid lid chamfer length or resolution")
		if (length == 0) return lid
		double top = lid.getMaxX()
		double depth = top - lid.getMinX()
		if (length >= depth)
			throw new IllegalArgumentException("Lid chamfer must be smaller than lid depth: " + length + " >= " + depth)
		def backend = new CSGManifold3d()
		Transform plane = new Transform().rotY(-90).movex(top)
		double sampleX = top - Math.min(Plane.getEPSILON(), depth / 2)
		if (!(sampleX < top && sampleX > lid.getMinX()))
			throw new IllegalArgumentException("No interior plane for lid chamfer profile")
		def profiles = backend.sliceAtZero(lid, new Transform().rotY(-90).movex(sampleX), 0d)
		List<CSG> cutters = []
		int outerContours = 0
		for (def profile : profiles) {
			def points = outline(profile)
			double area = 0
			for (int i = 0; i < points.size(); i++) {
				def a = points[i]
				def b = points[(i + 1) % points.size()]
				area += a.x * b.y - b.x * a.y
			}
			if (area <= 0) continue
			outerContours++
			for (int i = 0; i < points.size(); i++) {
				def a = points[i]
				def b = points[(i + 1) % points.size()]
				def previous = points[(i + points.size() - 1) % points.size()]
				double dx = b.x - a.x
				double dy = b.y - a.y
				double edgeLength = Math.hypot(dx, dy)
				if (edgeLength == 0)
					throw new IllegalArgumentException("Zero-length lid chamfer contour edge")
				double nx = -dy / edgeLength
				double ny = dx / edgeLength
				// A triangular prism removes equal inset and depth along each outer edge;
				List<Vector3d> wedge = [new Vector3d(a.x, a.y, -length), new Vector3d(b.x, b.y, -length),
					new Vector3d(a.x, a.y, 0), new Vector3d(b.x, b.y, 0),
					new Vector3d(a.x + nx * length, a.y + ny * length, 0),
					new Vector3d(b.x + nx * length, b.y + ny * length, 0)]
				CSG edgeCutter = backend.hull(wedge).transformed(plane)
				if (edgeCutter.getTriCount() == 0)
					throw new IllegalStateException("Empty chamfer edge wedge: " + wedge)
				cutters.add(edgeCutter)
				double turn = (a.x - previous.x) * dy - (a.y - previous.y) * dx
				if (turn < 0) {
					// Conical cutters close the round join at concave corners;
					List<Vector3d> corner = [new Vector3d(a.x, a.y, -length)]
					for (int side = 0; side < faces; side++) {
						double angle = 2 * Math.PI * side / faces
						corner.add(new Vector3d(a.x + length * Math.cos(angle), a.y + length * Math.sin(angle), 0))
					}
					cutters.add(backend.hull(corner).transformed(plane))
				}
			}
		}
		if (cutters.isEmpty())
			throw new IllegalArgumentException("Empty exterior profile for lid top chamfer")
		CSG cutter = backend.batchUnion(cutters as CSG[])
		CSG result = backend.difference(lid, cutter)
		if (result == null || result.getTriCount() == 0)
			throw new IllegalStateException("Lid top chamfer returned no geometry")
		Log.debug("Servo lid chamfer: top X=" + top + "; length=" + length + "; angle=45; exterior contours="
			+ outerContours + "; triangles=" + result.getTriCount())
		return result
	}
}

class ServoLid {
	final ServoLidChamfer chamferBuilder = new ServoLidChamfer()
	final ServoScrewSupport supportBuilder = new ServoScrewSupport()
	final ServoLidFit fitBuilder = new ServoLidFit()
	final ServoInsertionCutter diagnostics

	ServoLid(ServoInsertionCutter diagnostics) {
		this.diagnostics = diagnostics
	}

	CSG requireGeometry(CSG shape, String stage) {
		if (shape == null || shape.getTriCount() == 0)
			throw new IllegalStateException("Servo lid " + stage + " returned no geometry")
		return shape
	}

	List<CSG> build(CSG servo, CSG extrusion, double length, List screws, double diameterAllowance, int faces, double fitOutset, double supportConeHeightRadiusRatio = 1, int supportConeProfileSteps = 16, double chamfer = 0, List<CSG> supportBlocks = [], double supportOpacity = 1) {
		if (screws.size() != 2)
			throw new IllegalArgumentException("Servo lid requires exactly two registered mounting screws")
		if (!Double.isFinite(length) || length <= 0 || !Double.isFinite(diameterAllowance) || diameterAllowance <= 0 || faces < 3)
			throw new IllegalArgumentException("Invalid servo lid cylinder dimensions")
		def cylinders = screws.collect { screw ->
			double radius = (screw.headDiameter + diameterAllowance) / 2
			// The cylinder ends at the screw's head-top plane and extends toward its tip;
			requireGeometry(new Cylinder(radius, radius, length, faces).toCSG().toZMax()
				.movez(screw.headHeight).transformed(screw.pose), "cylinder")
		}
		def backend = new CSGManifold3d()
		CSG bridge = requireGeometry(backend.hull(cylinders as CSG[]), "cylinder hull")
		CSG lid = requireGeometry(backend.union(bridge, extrusion.clone()), "extrusion union")
		List<CSG> fitParts = []
		try {
			CSG extrusionHull = requireGeometry(backend.hull(extrusion.clone()), "fit extrusion hull")
			double fitBottom = bridge.getMinX()
			double stemShift = fitBottom - extrusionHull.getMinX()
			CSG alignedExtrusionHull = requireGeometry(extrusionHull.movex(stemShift), "fit extrusion alignment")
			Log.debug("Servo lid fit alignment: cylinder bottom X=" + fitBottom + "; extrusion shift X=" + stemShift
				+ "; aligned extrusion bottom X=" + alignedExtrusionHull.getMinX())
			CSG fitBlank = requireGeometry(backend.union(bridge, alignedExtrusionHull), "fit blank union")
			Log.debug("Servo lid fit blank: cylinder hull union extrusion hull; triangles=" + fitBlank.getTriCount())
			fitParts.add(fitBuilder.build(fitBlank, fitOutset))
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			diagnostics.reportFailure("Failed to create lid fit hole; retaining servo and red lid", error)
		}
		try {
			lid = requireGeometry(chamferBuilder.build(lid, chamfer, faces), "top chamfer")
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			diagnostics.reportFailure("Failed to chamfer lid top; retaining unchamfered lid", error)
		}
		lid = requireGeometry(backend.difference(lid, servo), "servo subtraction")
		for (def screw : screws)
			lid = requireGeometry(backend.difference(lid, screw.solid), "screw subtraction")
		lid.setIsHole(false)
		lid.setColor(Color.RED)
		lid.getStorage().set("servo-lid", true)
		Log.debug("Servo lid: cylinder diameter=" + (screws[0].headDiameter + diameterAllowance)
			+ "; thickness=" + length + "; triangles=" + lid.getTriCount() + "; red solid; servo and two screws subtracted")
		List<CSG> supportParts = []
		try {
			supportParts.add(supportBuilder.build(servo, screws, length, diameterAllowance, faces,
				supportConeHeightRadiusRatio, supportConeProfileSteps, supportBlocks, supportOpacity, fitParts))
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			diagnostics.reportFailure("Failed to create screw support; retaining servo, lid and fit hole", error)
		}
		return [lid] + fitParts + supportParts
	}
}

class ServoBodyPinGroup {
	CSG inBodyFrame(CSG body, CSG part) {
		if (!body.hasManipulator() || !part.hasManipulator())
			throw new IllegalArgumentException("Grouped geometry must have manipulators")
		if (body.getManipulator().is(part.getManipulator())) return part
		Transform pose = TransformFactory.affineToCSG(body.getManipulator()).inverse()
			.apply(TransformFactory.affineToCSG(part.getManipulator()))
		return part.transformed(pose)
	}

	CSG build(CSG body, CSG pin, def db, List<CSG> keepaways = [],
			Closure combine = { a, b -> new CSGManifold3d().union(a, b) }) {
		CSG grouped = combine(body, inBodyFrame(body, pin))
		for (CSG keepaway : keepaways)
			grouped = new CSGManifold3d().difference(grouped, inBodyFrame(body, keepaway))
		if (grouped == null || grouped.getTriCount() == 0)
			throw new IllegalStateException("Body and support pin union returned no geometry")
		grouped.syncProperties(db, body)
		grouped.setManipulator(body.getManipulator())
		grouped.setColor(body.getColor())
		grouped.setIsHole(false)
		grouped.setIsWireFrame(false)
		grouped.setManufacturing({ CSG incoming -> incoming })
		grouped.getStorage().set("servo-screw-support", true)
		grouped.getStorage().set("servo-body-with-pin", true)
		return grouped
	}
}

class myCadGen implements ICadGenerator{

	final ServoInsertionCutter servoCutter = new ServoInsertionCutter()
	final ServoMountingScrews servoMountingScrews = new ServoMountingScrews()
	final ServoSupportBlock supportBlock = new ServoSupportBlock(servoMountingScrews)
	double supportOpacity = 0.5
	final ServoLid servoLid = new ServoLid(servoCutter)
	final ServoBodyPinGroup bodyPinGroup = new ServoBodyPinGroup()
	final HornHolderBar linkBarBuilder = new HornHolderBar()
	double linkBarSize = 10
	double linkBarOffsetX = 23
	double lastLinkBarRotationDegrees = 35
	double lidFitOutset = 0.1
	double supportConeHeightRadiusRatio = 1.0
	int supportConeProfileSteps = 16
	double lidCylinderDiameterAllowance = 0.2
	String mountingScrewVitaminType = "chamferedScrew"
	String mountingScrewVitaminSize = "Num4_HalfInch_12"
	String mountingScrewDiameterOffsetParameter = "printerOffset"
	double mountingScrewSideClearance = 1.0
	double mountingScrewAxisZOffset = 0
	double mountingScrewHeadFaceOffset = 0
	double chamfer = 1
	final double SERVOhORNCIRCLERad = 12
	final double SERVOhORNCIRCLERHeight = 9
	final double SupportPinDistanceFromBottom = 2
	final double SupportPinDiameter = 10
	final double SupportPinHeight = 5
	final int NumberOfFaces = 64
	CSG mountKeepaway = new Cylinder(SERVOhORNCIRCLERad-2,SERVOhORNCIRCLERad-2, SERVOhORNCIRCLERHeight,NumberOfFaces).toCSG().toZMin()
	
	eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance csgdb;
	double offsetFromLinkToMounts = 30
	public myCadGen(eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance db) {
		csgdb=db;
	}
	private ArrayList<CSG> placedVitamins(def vitamins, Affine manipulator, TransformNR offset = new TransformNR(), boolean wireFrame = true, double servoRotation = 90, Map mountingScrewPairs = [:]) {
		ArrayList<CSG> placedParts = []
		// Bake poses into geometry; CaDoodle creates fresh meshes without mesh-only offsets;
		for (def vitamin : vitamins.findAll { wireFrame || it.getType() != "hobbyServo" }) {
			try {
				CSG origin = MobileBaseCadManager.vitaminMakeCSG(csgdb, vitamin)
				boolean isServo = vitamin.getType() == "hobbyServo"
				def parts = isServo ? servoCutter.build(origin.rotz(90), {
					servoCutter.mountingFlangeEdge(Vitamins.getConfiguration(vitamin.getType(), vitamin.getSize()))
				}) : [origin]
				if (isServo && parts.size() == 2) {
					try {
						def lidParts = buildServoLid(vitamin, servoRotation, parts[0], parts[1], mountingScrewPairs.get(vitamin.getName(), []))
						parts = [parts[0]] + lidParts
					} catch (VirtualMachineError | ThreadDeath fatal) {
						throw fatal
					} catch (Throwable error) {
						servoCutter.reportFailure("Failed to build servo lid; retaining servo hole geometry", error)
						parts = [parts[0]]
					}
				}
				for (int partIndex = 0; partIndex < parts.size(); partIndex++) {
					CSG part = parts[partIndex]
					boolean isLid = part.getStorage().getValue("servo-lid").orElse(false)
					boolean isFitHole = part.getStorage().getValue("servo-lid-fit").orElse(false)
					boolean isSupport = part.getStorage().getValue("servo-screw-support").orElse(false)
					appendGeometry(placedParts, "vitamin " + vitamin.getType()) {
						CSG local = isServo ? part.rotz(servoRotation-90) : part
						CSG placed = local.transformed(TransformFactory.nrToCSG(vitamin.getLocation()))
							.transformed(TransformFactory.nrToCSG(offset))
						placed.syncProperties(csgdb, origin)
						if (isServo)
							placed.setIsHole(!(isLid || isSupport))
						if (isLid) {
							placed.setColor(Color.RED)
							placed.getStorage().set("servo-lid", true)
							placed.setManufacturing({ CSG incoming -> incoming })
						}
						if (isFitHole) {
							placed.getStorage().set("servo-lid-fit", true)
							placed.getStorage().set("servo-vitamin-owner", vitamin.getName())
							placed.setManufacturing({ CSG incoming -> incoming })
						}
						if (isSupport) {
							placed.setColor(part.getColor())
							placed.getStorage().set("servo-screw-support", true)
							placed.getStorage().set("servo-vitamin-owner", vitamin.getName())
							placed.setManufacturing({ CSG incoming -> incoming })
						}
						placed.setIsWireFrame(isServo ? false : wireFrame)
						placed.setManipulator(manipulator)
						return placed
					}
				}
			} catch (VirtualMachineError | ThreadDeath fatal) {
				throw fatal
			} catch (Throwable error) {
				servoCutter.reportFailure("Failed to load vitamin " + vitamin.getType() + "; retaining previously generated geometry", error)
			}
		}
		return placedParts
	}
	double screwHeadDiameter(Map dimensions, CSG screw) {
		double nominal = servoMountingScrews.dimension(dimensions, "headDiameter")
		double offset = 0
		if (screw.getParameters(csgdb).contains(mountingScrewDiameterOffsetParameter)) {
			def parameter = csgdb.get(mountingScrewDiameterOffsetParameter)
			if (parameter == null)
				throw new IllegalArgumentException("Missing screw vitamin parameter " + mountingScrewDiameterOffsetParameter)
			offset = parameter.getMM()
			if (!Double.isFinite(offset) || offset < 0)
				throw new IllegalArgumentException("Invalid screw vitamin diameter offset: " + offset)
		}
		Log.debug("Servo lid screw head: configuration diameter=" + nominal + "; " + mountingScrewDiameterOffsetParameter
			+ "=" + offset + "; effective diameter=" + (nominal + offset) + "; cylinder diameter=" + (nominal + offset + lidCylinderDiameterAllowance))
		return nominal + offset
	}

	private List<CSG> buildServoLid(def vitamin, double servoRotation, CSG servo, CSG extrusion, List<VitaminLocation> screws) {
		if (screws.size() != 2)
			throw new IllegalArgumentException("No complete mounting screw pair for " + vitamin.getName())
		Transform toSliceFrame = new Transform().rotZ(90 - servoRotation)
			.apply(TransformFactory.nrToCSG(vitamin.getLocation()).inverse())
		def screwGeometry = screws.collect { screw ->
			Map dimensions = Vitamins.getConfiguration(screw.getType(), screw.getSize())
			Transform pose = toSliceFrame.copy().apply(TransformFactory.nrToCSG(screw.getLocation()))
			CSG screwModel = MobileBaseCadManager.vitaminMakeCSG(csgdb, screw)
			[headDiameter: screwHeadDiameter(dimensions, screwModel),
			 headHeight: servoMountingScrews.dimension(dimensions, "headHeight"),
			 boltLength: servoMountingScrews.dimension(dimensions, "boltLength"), pose: pose,
			 solid: screwModel.transformed(pose)]
		}
		Map servoDimensions = Vitamins.getConfiguration(vitamin.getType(), vitamin.getSize())
		double flangeLength = servoMountingScrews.dimension(servoDimensions, "flangeLongDimention")
		double bodyLength = servoMountingScrews.dimension(servoDimensions, "servoThickDimentionThickness")
		double cylinderHeight = (flangeLength - bodyLength) / 2
		List<CSG> supportBlocks = []
		try {
			supportBlocks.add(supportBlock.build(servoDimensions, SupportPinDistanceFromBottom, chamfer,
				servoCutter.mountingFlangeEdge(servoDimensions)).rotz(90))
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to build servo support block; retaining cones, lid and fit hole", error)
		}
		return servoLid.build(servo, extrusion, cylinderHeight, screwGeometry, lidCylinderDiameterAllowance, NumberOfFaces, lidFitOutset,
			supportConeHeightRadiusRatio, supportConeProfileSteps, chamfer, supportBlocks, supportOpacity)
	}

	private ArrayList<CSG> outputParts(ArrayList<CSG> parts) {
		ArrayList<CSG> output = parts.findAll { !it.getStorage().getValue("servo-lid-fit").orElse(false) }
		Log.debug("Servo CAD output: omitted " + (parts.size() - output.size()) + " internal lid keepaways; returning " + output.size() + " objects")
		return output
	}

	private boolean isServoGeneratedPart(CSG part) {
		return part.getStorage().getValue("servo-lid").orElse(false)
			|| part.getStorage().getValue("servo-lid-fit").orElse(false)
			|| part.getStorage().getValue("servo-screw-support").orElse(false)
	}

	private void appendGeometry(ArrayList<CSG> back, String stage, Closure generate) {
		try {
			CSG shape = generate()
			if (shape == null || shape.getTriCount() == 0)
				throw new IllegalStateException(stage + " returned no geometry")
			back.add(shape)
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to generate " + stage + "; retaining previously generated geometry", error)
		}
	}
	private CSG hornMount(def hornVitamin, TransformNR offset, Affine manipulator) {
		CSG horn = MobileBaseCadManager.vitaminMakeCSG(csgdb, hornVitamin)
		CSG mount = new Cylinder(SERVOhORNCIRCLERad,SERVOhORNCIRCLERad, SERVOhORNCIRCLERHeight,NumberOfFaces).toCSG().toZMin()
			.difference(horn.intersect(mountKeepaway))
			.transformed(TransformFactory.nrToCSG(hornVitamin.getLocation()))
			.transformed(TransformFactory.nrToCSG(offset))
		mount.setManipulator(manipulator)
		return mount
	}
	private void appendBodyWithPin(ArrayList<CSG> parts, String owner, double halfHeight, Affine manipulator) {
		ArrayList<CSG> pins = []
		appendGeometry(pins, "support pin") { supportPin(halfHeight, manipulator) }
		if (pins.isEmpty()) return
		CSG pin = pins[0]
		try {
			def bodies = parts.findAll { part ->
				part.getStorage().getValue("servo-screw-support").orElse(false)
					&& part.getStorage().getValue("servo-vitamin-owner").filter { it == owner }.isPresent()
			}
			if (bodies.size() != 1)
				throw new IllegalStateException("Expected one body for servo " + owner + ", found " + bodies.size())
			CSG body = bodies[0]
			def keepaways = parts.findAll { part ->
				part.getStorage().getValue("servo-lid-fit").orElse(false)
					&& part.getStorage().getValue("servo-vitamin-owner").filter { it == owner }.isPresent()
			}
			CSG grouped = bodyPinGroup.build(body, pin, csgdb, keepaways)
			grouped.getStorage().set("servo-vitamin-owner", owner)
			parts.set(parts.indexOf(body), grouped)
			Log.debug("Servo body/support pin: " + owner + "; triangles=" + grouped.getTriCount() + "; one solid in body frame")
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to group body and support pin; retaining separate geometry", error)
			parts.add(pin)
		}
	}

	private CSG supportPin(double servoHalfHeight, Affine manipulator) {
		double radius = SupportPinDiameter / 2
		double gapRadius = (SupportPinDiameter + 5) / 2

		CSG pin = new Cylinder(radius-chamfer, radius, chamfer, NumberOfFaces).toCSG().toZMin()
			.union(new Cylinder(radius, radius, SupportPinHeight-chamfer, NumberOfFaces).toCSG().toZMin().movez(chamfer))
			.union(new Cylinder(gapRadius, gapRadius, SupportPinDistanceFromBottom, NumberOfFaces).toCSG().toZMin().movez(SupportPinHeight))
			.movez(-servoHalfHeight-SupportPinDistanceFromBottom-SupportPinHeight)
		pin.setManipulator(manipulator)
		return pin
	}
	private CSG footWithRod(DHLink link, Affine manipulator) {
		double linkLength = Math.abs(link.getR())
		if (offsetFromLinkToMounts < 0 || offsetFromLinkToMounts >= linkLength)
			throw new IllegalArgumentException("offsetFromLinkToMounts must be nonnegative and less than the final link length")

		CSG rod = new Cylinder(5, 5, linkLength - offsetFromLinkToMounts, NumberOfFaces).toCSG().toZMin()
			.roty(90)
		CSG foot = new Sphere(7.5).toCSG().union(rod)
		foot.setManipulator(manipulator)
		return foot
	}
	private Map registerServoMountingScrews(DHParameterKinematics limb, int linkNumber, double servoRotation) {
		Map pairs = [:]
		try {
			def configuration = limb.getLinkConfiguration(linkNumber)
			def servos = configuration.getVitamins().findAll { it.getType() == "hobbyServo" }
			if (servos.isEmpty()) return pairs
			def manager = MobileBaseCadManager.get(csgdb, configuration)
			if (manager == null)
				throw new IllegalStateException("Cannot name mounting screws without the owning CAD manager for " + limb.getScriptingName())
			int limbIndex = manager.getMobileBase().getAllDHChains().indexOf(limb)
			Map screwDimensions = Vitamins.getConfiguration(mountingScrewVitaminType, mountingScrewVitaminSize)
			for (VitaminLocation servo : servos) {
				Map servoDimensions = Vitamins.getConfiguration(servo.getType(), servo.getSize())
				pairs[servo.getName()] = servoMountingScrews.update(configuration, servo, limb.getScriptingName(), limbIndex, linkNumber,
					servoRotation, mountingScrewVitaminType, mountingScrewVitaminSize, servoDimensions, screwDimensions,
					servoCutter.mountingFlangeEdge(servoDimensions), mountingScrewSideClearance,
					mountingScrewAxisZOffset, mountingScrewHeadFaceOffset)
			}
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to register servo mounting screws; retaining servo geometry", error)
		}
		return pairs
	}

	@Override
	public ArrayList<CSG> generateCad(DHParameterKinematics d, int i) {
		def conf = d.getLinkConfiguration(i)
		double servoRotation = i == 1 ? 180 : 90
		def servo = Vitamins.getConfiguration(conf.getElectroMechanicalType(), conf.getElectroMechanicalSize())
		double halfHeight = servo.servoShaftSideHeight / 2
		conf.getElectroMechanicalVitamin().getLocation().setZ(
			halfHeight - servo.bottomOfFlangeToTopOfBody + servo.flangeThickness)
		conf.getShaftVitamin().getLocation().setZ(halfHeight)
		Map mountingScrewPairs = registerServoMountingScrews(d, i, servoRotation)
		TransformNR offset = d.getDHStep(i).inverse();
		
		ArrayList<CSG> back =[]

		Affine lastLinkAffine = i==0? d.getRootListener() :d.getListener(i-1);
		Affine manipulator = d.getListener(i);
		
		back.addAll(placedVitamins(d.getAbstractLink(i).getOriginVitamins(),
				manipulator,offset,false,servoRotation,mountingScrewPairs));
		back.addAll(placedVitamins(d.getAbstractLink(i).getDefaultVitamins(),
				manipulator,new TransformNR(),false,servoRotation,mountingScrewPairs));
		back.addAll(placedVitamins(d.getAbstractLink(i).getPreviousLinkVitamins(),
				lastLinkAffine,new TransformNR(),false,servoRotation,mountingScrewPairs));
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		back.addAll(placedVitamins(d.getAbstractLink(i).getOriginVitamins(),
				manipulator,offset,true,servoRotation,mountingScrewPairs));
		back.addAll(placedVitamins(d.getAbstractLink(i).getDefaultVitamins(),
				manipulator,new TransformNR(),true,servoRotation,mountingScrewPairs));
		back.addAll(placedVitamins(d.getAbstractLink(i).getPreviousLinkVitamins(),
				lastLinkAffine,new TransformNR(),true,servoRotation,mountingScrewPairs));
		for(CSG c:back) {
			if( c!=null && !isServoGeneratedPart(c)) {
				c.setManufacturing({return null})
				c.setIsHole(true);
			}
		}
		appendGeometry(back, "horn mount") { hornMount(conf.getShaftVitamin(), offset, manipulator) }
		appendBodyWithPin(back, conf.getElectroMechanicalVitamin().getName(), halfHeight, lastLinkAffine)
		appendGeometry(back, "horn-holder support bar") {
			double height = 2 * halfHeight + SupportPinDistanceFromBottom + SupportPinHeight + SERVOhORNCIRCLERHeight
			double theta = d.getChain().getLinks().get(i).getTheta()
			double adjustment = i == d.getNumberOfLinks() - 1 ? lastLinkBarRotationDegrees : 0
			double barAngle = theta - Math.toRadians(adjustment)
			CSG bar = linkBarBuilder.build(linkBarSize, linkBarOffsetX, height, SERVOhORNCIRCLERHeight, chamfer, barAngle,
				conf.getShaftVitamin().getLocation(), offset, manipulator,
				Color.color(Color.PURPLE.getRed(), Color.PURPLE.getGreen(), Color.PURPLE.getBlue(), supportOpacity))
			bar.getStorage().set("servo-vitamin-owner", conf.getElectroMechanicalVitamin().getName())
			Log.debug("Servo horn-holder bar: limb=" + d.getScriptingName() + "; link=" + i + "; square side=" + linkBarSize
				+ "; holder-local X offset=" + linkBarOffsetX + "; holder-local Z=[" + (SERVOhORNCIRCLERHeight - height)
				+ "," + SERVOhORNCIRCLERHeight + "]; height=" + height
				+ "; DH theta degrees=" + Math.toDegrees(theta) + "; last-link adjustment degrees=" + adjustment + "; applied Z adjustment degrees=" + (-adjustment) + "; total bar degrees=" + Math.toDegrees(barAngle)
				+ "; X offset then Z rotation then horn pose then inverse DH; horn-holder/current-link frame")
			return bar
		}
		if (i == d.getNumberOfLinks() - 1) {
			appendGeometry(back, "foot") { footWithRod(d.getChain().getLinks().get(i), manipulator) }
		}
		return outputParts(back);
	}

	@Override
	public ArrayList<CSG> generateBody(MobileBase b) {
		ArrayList<CSG> back =[]
		back.addAll(placedVitamins(b.getVitamins(),b.getRootListener(),new TransformNR(),false));
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		back.addAll(placedVitamins(b.getVitamins(),b.getRootListener()));
		for(CSG c:back) {
			if (!isServoGeneratedPart(c))
				c.setManufacturing({return null})
		}
		for(DHParameterKinematics kin:b.getAllDHChains()) {
			CSG limbRoot =new Cube(1).toCSG()
			limbRoot.setManipulator(kin.getRootListener())
			back.add(limbRoot)

		}
		return outputParts(back);
	}
	
	
}

return new myCadGen(csgdb)


