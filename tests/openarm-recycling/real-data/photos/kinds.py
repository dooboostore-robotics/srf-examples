"""남의 이름 → 우리 여덟 종류. 재질이 먼저이고, 알 수 없는 것은 None (가르치지도 세지도 않는다)"""

ENHANCED = {"cardboard": "paper", "hard_plastic": "plastic", "soft_plastic": "film", "metal": "metal"}

TACO = {
    "Aluminium foil": "metal", "Metal bottle cap": "metal", "Food Can": "metal", "Aerosol": "metal", "Drink can": "metal", "Metal lid": "metal", "Pop tab": "metal", "Scrap metal": "metal",
    "Toilet tube": "paper", "Other carton": "paper", "Egg carton": "paper", "Corrugated carton": "paper", "Meal carton": "paper", "Pizza box": "paper", "Magazine paper": "paper", "Tissues": "paper", "Wrapping paper": "paper",
    "Normal paper": "paper", "Paper bag": "paper",
    "Drink carton": "carton", "Paper cup": "carton",
    "Other plastic bottle": "plastic", "Clear plastic bottle": "plastic", "Plastic bottle cap": "plastic", "Disposable plastic cup": "plastic", "Other plastic cup": "plastic", "Plastic lid": "plastic", "Spread tub": "plastic", "Tupperware": "plastic",
    "Disposable food container": "plastic", "Other plastic container": "plastic", "Plastic utensils": "plastic", "Plastic straw": "plastic", "Squeezable tube": "plastic",
    "Plastic film": "film", "Six pack rings": "film", "Garbage bag": "film", "Other plastic wrapper": "film", "Single-use carrier bag": "film", "Polypropylene bag": "film", "Crisp packet": "film",
    "Glass bottle": "glass", "Glass cup": "glass", "Glass jar": "glass",
    "Foam cup": "styrofoam", "Foam food container": "styrofoam", "Styrofoam piece": "styrofoam",
    "Battery": "other", "Plastic glooves": "other", "Rope & strings": "other", "Shoe": "other",
}

def bower(thing, material):
    thing, material = thing or "", material or ""
    if thing in ("Gable Top Carton", "Aseptic Flat Top Carton"):
        return "carton"
    if thing == "Battery":
        return "other"
    if thing == "Cup/Tub/Bowl/Bucket" and material.startswith("Fiber"):
        return "carton"
    if material == "Metal":
        return "metal"
    if material.startswith("Glass"):
        return "glass"
    if material == "Plastic - Soft":
        return "film"
    if material == "Plastic - Hard":
        return "plastic"
    if material.startswith("Fiber"):
        return "paper"
    return None  # Composite · 전자제품 · 빈칸
