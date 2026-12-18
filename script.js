// Find the mobile menu button and its navigation links.
const menu = document.getElementById('menu');
const links = document.getElementById('links');

// Close the menu and update what assistive technology announces.
function closeMenu() {
  links.classList.remove('open');
  menu.setAttribute('aria-expanded', 'false');
  menu.setAttribute('aria-label', 'Open navigation');
}

// Toggle the menu and keep the button state in sync.
menu.addEventListener('click', () => {
  const open = links.classList.toggle('open');
  menu.setAttribute('aria-expanded', String(open));
  menu.setAttribute('aria-label', open ? 'Close navigation' : 'Open navigation');
});

// Close the menu after a link is selected.
links.querySelectorAll('a').forEach(link => link.addEventListener('click', closeMenu));

// Escape closes the menu and returns keyboard focus to its button.
document.addEventListener('keydown', event => {
  if (event.key === 'Escape' && links.classList.contains('open')) {
    closeMenu();
    menu.focus();
  }
});

// Set the footer year to the current year.
document.getElementById('year').textContent = new Date().getFullYear();